"""Offline R30 vs FULL_DEMO control-law verification. No probe, serial or motor I/O.

Builds two shared libraries from the same R30 macro set:
  * R30       : Stand_Balance/User/balance.c  + Fixed_Balance/User/fixed_motion.h
  * FULL_DEMO : Full_Function_Demo/User/balance.c + User/fixed_motion.h (+FULL_DEMO)
plus a tiny C wrapper exposing balance_step() and read-only test probes.

Checks:
  A. Zero-command R30 comparison uses explicit MotionCmd{0,0,0.120,0}:
     48 random states (leg 115..125 mm), 8 new-height states (145..153 mm) and
     8 starting-frame states; R30 vs FULL_DEMO raw 6-channel torques and
     internal R30 state fields.
     A2. NULL command now defaults to leg=0.150 (MOTION_LEG_CENTER): equals
     explicit leg=0.150, with leg force feed-forward checked at 120/150 mm.
  B. Motion commands: iref/yawref integration, velocity weight in x[3],
     yaw-rate turn differential, leg force (0.105..0.160 m and leg_rate),
     saturation limits and invalid-command fallbacks (center 0.150).
  C. R5: standstill R30 parity (near_origin/crawl/trim/assist/load), then
     motion_used latch with x[2]=clip(path-iref,0.40), trim=0, while
     near_origin/crawl/fixed_assist/fixed_load compensation are restored
     (near_origin/crawl re-engage whenever the command is still; assist and
     load are active in motion mode too).
  D. 10 x 7 s closed-loop runs (MuJoCo plant when available, otherwise
     deterministic multi-step sequences) under R30 zero command with explicit
     leg=0.120.
  E. 3.0 m/s steady state at 150 mm in R5 motion mode: x[2]=clip(path-iref,
     0.40), no 2.3x blend/near_origin/trim; fixed_load compensation applied;
     output caps 2.0/0.60 N m enforced.

Run with the MuJoCo venv for the closed-loop section:
  .\\04-工具\\wheel_sim\\.venv\\Scripts\\python.exe -X utf8 04-工具/stand_test/verify_full_control.py
Without MuJoCo (e.g. the system Python) section D falls back to deterministic
multi-step sample sequences; zero-command equality still runs.
"""
import ctypes as ct
from collections import deque
import math
import os
from pathlib import Path
import random
import re
import shutil
import subprocess
import sys
import time

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
USER = ROOT / "03-固件工程" / "Full_Function_Demo" / "User"
BASE = ROOT / "03-固件工程" / "Stand_Balance" / "User"
FIXED_USER = ROOT / "03-固件工程" / "Fixed_Balance" / "User"
TMP_ROOT = ROOT / "99-临时文件"

R30_DEFS = ["-DFIXED_DIRECT", "-DFIXED_FAST", "-DFIXED_NO_RUN_ENVELOPE",
            "-DFIXED_R17", "-DFIXED_R19", "-DFIXED_R20", "-DFIXED_R21",
            "-DFIXED_R22", "-DFIXED_R27", "-DFIXED_R28", "-DFIXED_R29",
            "-DFIXED_R30"]
# R30's actual define set (Fixed_Balance.uvprojx). Note FIXED_R24 is NOT set:
# the R24 deadband was withdrawn in R26 and is compiled out of R30.
DT = 0.002
DEG = math.pi / 180.0
CAPS = [2.0, 2.0, 0.60, 2.0, 2.0, 0.60]
TOL_ZERO = 1e-5          # required zero-command torque match (N m)
TOL_DERIVED = 5e-4       # derived closed-form motion checks (float/double mix)
TOL_FIELD = 1e-5         # internal field match under zero command
BAR = "=" * 78

# Full_Function_Demo motion_config.h defaults (the script builds without -D
# overrides). R30 hardcodes 120 mm in balance.c, so explicit leg=0.120 is the
# R30-equivalence reference; NULL now means MOTION_LEG_CENTER (150 mm).
R30_LEG = 0.120
LEG_CENTER = 0.150       # MOTION_LEG_CENTER
LEG_MIN = 0.105          # MOTION_LEG_MIN
LEG_MAX = 0.160          # MOTION_LEG_MAX

WRAPPER = r"""
#include "stand.h"
#include "fixed_motion.h"

unsigned wrap_size(void) { return (unsigned)sizeof(Balance); }

int wrap_step(Balance *b, const Sample *s, float out[N], int starting,
              float speed, float turn, float leg, float leg_rate)
{
#ifdef R30_BASELINE
    (void)speed; (void)turn; (void)leg; (void)leg_rate;
    return balance_step(b, s, out, starting);
#else
    MotionCmd cmd;
    cmd.speed = speed; cmd.turn = turn; cmd.leg = leg; cmd.leg_rate = leg_rate;
    return balance_step(b, s, out, starting, &cmd);
#endif
}

int wrap_step_null(Balance *b, const Sample *s, float out[N], int starting)
{
#ifdef R30_BASELINE
    return balance_step(b, s, out, starting);
#else
    return balance_step(b, s, out, starting, 0);
#endif
}

void wrap_assist(Balance *b, const Sample *s, float out[N]) { fixed_assist(b, s, out); }
void wrap_sent(Balance *b, const float out[N], float ramp, int clipped) { fixed_sent(b, out, ramp, clipped); }
float wrap_position(const Balance *b) { return fixed_position(b); }
float wrap_length(const Balance *b, int i) { return b->length[i]; }
float wrap_tilt(const Balance *b, int i) { return b->tilt[i]; }
float wrap_path(const Balance *b) { return b->path; }
float wrap_speed(const Balance *b) { return b->speed; }
float wrap_yaw(const Balance *b) { return b->yaw; }
float wrap_trim(const Balance *b) { return b->trim; }
float wrap_blend(const Balance *b) { return b->blend; }
float wrap_near_origin(const Balance *b) { return b->near_origin; }
float wrap_crawl(const Balance *b) { return b->crawl; }
float wrap_load(const Balance *b) { return b->load; }
float wrap_load_magnitude(const Balance *b) { return b->load_magnitude; }
float wrap_compensation(const Balance *b) { return b->compensation; }
void wrap_set_path(Balance *b, float v) { b->path = v; }
void wrap_set_speed(Balance *b, float v) { b->speed = v; }
void wrap_set_yaw(Balance *b, float v) { b->yaw = v; }
void wrap_set_trim(Balance *b, float v) { b->trim = v; }
void wrap_set_crawl(Balance *b, float v) { b->crawl = v; }
void wrap_set_load(Balance *b, float v) { b->load = v; }
void wrap_set_load_magnitude(Balance *b, float v) { b->load_magnitude = v; }
void wrap_set_settle(Balance *b, float v) { b->settle = v; }
void wrap_set_initialized(Balance *b, int v) { b->initialized = v; }
#ifdef FIXED_R27
float wrap_request(const Balance *b, int i) { return b->request[i]; }
float wrap_assist_state(const Balance *b, int i) { return b->assist[i]; }
float wrap_slow_speed(const Balance *b, int i) { return b->slow_speed[i]; }
float wrap_rolling(const Balance *b, int i) { return b->rolling[i]; }
#endif
#ifdef FULL_DEMO
float wrap_iref(const Balance *b) { return b->iref; }
float wrap_yawref(const Balance *b) { return b->yawref; }
float wrap_speed_cmd(const Balance *b) { return b->speed_cmd; }
float wrap_turn_cmd(const Balance *b) { return b->turn_cmd; }
float wrap_leg_cmd(const Balance *b) { return b->leg_cmd; }
float wrap_leg_rate(const Balance *b) { return b->leg_rate; }
void wrap_set_iref(Balance *b, float v) { b->iref = v; }
void wrap_set_yawref(Balance *b, float v) { b->yawref = v; }
int wrap_motion_used(const Balance *b) { return b->motion_used; }
void wrap_set_motion_used(Balance *b, int v) { b->motion_used = v; }
#endif
"""

COMMON_FIELDS = ["path", "speed", "yaw", "trim", "blend", "near_origin",
                 "crawl", "load", "load_magnitude", "compensation"]
FULL_PROBES = ["iref", "yawref", "speed_cmd", "turn_cmd", "leg_cmd", "leg_rate"]
COMMON_SETTERS = ["path", "speed", "yaw", "trim", "crawl", "load",
                  "load_magnitude", "settle"]

# ---------------------------------------------------------------------------
# C library build / ctypes access
# ---------------------------------------------------------------------------

def find_gcc():
    for candidate in (os.environ.get("CC"), shutil.which("gcc"),
                      r"E:\app\dev c++\Dev-Cpp\MinGW64\bin\gcc.exe"):
        if candidate and Path(candidate).exists():
            return candidate
    raise SystemExit("gcc not found; set CC or install MinGW gcc")


def build_variant(folder, kind, gcc):
    """kind: 'r30' (baseline), 'full' (FULL_DEMO), 'off' (new code without FULL_DEMO)."""
    folder.mkdir(parents=True, exist_ok=True)
    if kind == "r30":
        for name in ("balance.c", "stand.h", "gains.h"):
            shutil.copy2(BASE / name, folder / name)
        shutil.copy2(FIXED_USER / "fixed_motion.h", folder / "fixed_motion.h")
        defines = ["-DR30_BASELINE"]
    else:
        for name in ("balance.c", "stand.h", "gains.h", "fixed_motion.h",
                     "motion_config.h"):
            shutil.copy2(USER / name, folder / name)
        defines = ["-DFULL_DEMO"] if kind == "full" else []
    (folder / "wrap.c").write_text(WRAPPER, encoding="ascii")
    exe = folder / ("lib_%s.dll" % kind)
    env = os.environ.copy()
    env.update(TMP=str(folder), TEMP=str(folder), TMPDIR=str(folder))
    env["PATH"] = str(Path(gcc).parent) + os.pathsep + env["PATH"]
    cmd = [gcc, "-std=c99", "-Wall", "-Wextra", "-Werror", "-O2", "-shared",
           *R30_DEFS, *defines, "balance.c", "wrap.c", "-o", exe.name, "-lm"]
    subprocess.run(cmd, cwd=str(folder), check=True, env=env)
    return exe


class Lib:
    def __init__(self, path, full, tag):
        self.dll = ct.CDLL(str(path))
        self.full = full
        self.tag = tag
        d = self.dll
        Fp, Vp, I, Cf = ct.POINTER(ct.c_float), ct.c_void_p, ct.c_int, ct.c_float
        d.wrap_size.restype = ct.c_uint
        d.wrap_size.argtypes = []
        self.size = int(d.wrap_size())
        d.wrap_step.restype = I
        d.wrap_step.argtypes = [Vp, Fp, Fp, I, Cf, Cf, Cf, Cf]
        d.wrap_step_null.restype = I
        d.wrap_step_null.argtypes = [Vp, Fp, Fp, I]
        d.wrap_assist.restype = None
        d.wrap_assist.argtypes = [Vp, Fp, Fp]
        d.wrap_sent.restype = None
        d.wrap_sent.argtypes = [Vp, Fp, Cf, I]
        d.wrap_position.restype = Cf
        d.wrap_position.argtypes = [Vp]
        for name in COMMON_FIELDS:
            fn = getattr(d, "wrap_" + name)
            fn.restype = Cf
            fn.argtypes = [Vp]
        for name in ("length", "tilt"):
            fn = getattr(d, "wrap_" + name)
            fn.restype = Cf
            fn.argtypes = [Vp, I]
        for name in COMMON_SETTERS:
            fn = getattr(d, "wrap_set_" + name)
            fn.restype = None
            fn.argtypes = [Vp, Cf]
        d.wrap_set_initialized.restype = None
        d.wrap_set_initialized.argtypes = [Vp, I]
        for name in ("assist_state", "request", "slow_speed", "rolling"):
            if hasattr(d, "wrap_" + name):
                fn = getattr(d, "wrap_" + name)
                fn.restype = Cf
                fn.argtypes = [Vp, I]
        if full:
            for name in FULL_PROBES:
                fn = getattr(d, "wrap_" + name)
                fn.restype = Cf
                fn.argtypes = [Vp]
            for name in ("iref", "yawref"):
                fn = getattr(d, "wrap_set_" + name)
                fn.restype = None
                fn.argtypes = [Vp, Cf]
            d.wrap_motion_used.restype = I
            d.wrap_motion_used.argtypes = [Vp]
            d.wrap_set_motion_used.restype = None
            d.wrap_set_motion_used.argtypes = [Vp, I]

    def new_ctl(self, buf=None):
        return Ctl(self, buf)


class Ctl:
    def __init__(self, lib, buf=None):
        self.lib = lib
        self.buf = buf if buf is not None else ct.create_string_buffer(lib.size)
        self.ptr = ct.cast(self.buf, ct.c_void_p)
        self.out = (ct.c_float * 6)()

    def clone(self):
        data = ct.string_at(self.buf, self.lib.size)
        return Ctl(self.lib, ct.create_string_buffer(data, self.lib.size))

    def get(self, name, index=None):
        fn = getattr(self.lib.dll, "wrap_" + name)
        if name == "motion_used":
            return int(fn(self.ptr))
        return float(fn(self.ptr) if index is None else fn(self.ptr, index))

    def set(self, name, value):
        if name == "initialized":
            self.lib.dll.wrap_set_initialized(self.ptr, int(value))
        elif name == "motion_used":
            self.lib.dll.wrap_set_motion_used(self.ptr, int(value))
        else:
            getattr(self.lib.dll, "wrap_set_" + name)(self.ptr, float(value))

    def step(self, sample, speed=0.0, turn=0.0, leg=LEG_CENTER, rate=0.0,
             starting=0, null=False):
        arr = to_arr(sample)
        if null:
            ret = self.lib.dll.wrap_step_null(self.ptr, arr, self.out, starting)
        else:
            ret = self.lib.dll.wrap_step(self.ptr, arr, self.out, starting,
                                         speed, turn, leg, rate)
        return int(ret), [float(self.out[i]) for i in range(6)]

    def assist(self, sample):
        arr = to_arr(sample)
        self.lib.dll.wrap_assist(self.ptr, arr, self.out)

    def sent(self, ramp, clipped):
        self.lib.dll.wrap_sent(self.ptr, self.out, ramp, clipped)

    def position(self):
        return float(self.lib.dll.wrap_position(self.ptr))


def to_arr(sample):
    if isinstance(sample, ct.Array):
        return sample
    return (ct.c_float * 17)(*sample)


def free_lib(lib):
    if os.name == "nt":
        try:
            import _ctypes
            _ctypes.FreeLibrary(lib.dll._handle)
        except Exception:
            pass


# ---------------------------------------------------------------------------
# Sample / kinematics helpers (pure Python, no MuJoCo needed)
# ---------------------------------------------------------------------------
E, U, V = 0.0475, 0.090, 0.160
GRAV_TERM = (3.15 / 2 + 0.35 * 0.14) * (4.95 / 5.09) * 9.81  # 15.493 N


def inverse_hips(length, angle):
    """Plant inverse kinematics; returns (qA, qE) joint angles (rad)."""
    x, z = -length * math.sin(angle), length * math.cos(angle)
    res = []
    for a, sign in ((-E, 1.0), (E, -1.0)):
        r = math.hypot(x - a, z)
        q = math.atan2(z, x - a) + sign * math.acos((r * r + U * U - V * V) / (2 * r * U))
        res.append(q)
    return res[0], res[1]


def make_sample(length=0.120, theta=0.0, pitch=0.0, roll=0.0,
                hip_vel=(0.0, 0.0, 0.0, 0.0), wheel_vel=(0.0, 0.0),
                wheel_pos=(0.0, 0.0), wx=0.0, wy=0.0, wz=0.0):
    qa, qe = inverse_hips(length, theta - pitch)
    la, le = qa - math.pi / 2, qe - math.pi / 2
    return [la, le, wheel_pos[0], la, le, wheel_pos[1],
            hip_vel[0], hip_vel[1], wheel_vel[0],
            hip_vel[2], hip_vel[3], wheel_vel[1],
            pitch, roll, wx, wy, wz]


def leg_solve(qa, qe, va=0.0, ve=0.0, wy=0.0):
    """Same geometry as balance.c solve(); returns l/angle/la/le/ba/be/dl/rate."""
    a, b = -U * math.sin(qa), U * math.cos(qa)
    c, d = -U * math.sin(qe), U * math.cos(qe)
    dx, dz = 2 * E + c - a, d - b
    h = math.sqrt(V * V / (dx * dx + dz * dz) - 0.25)
    x, z = (a + c) * 0.5 - h * dz, (b + d) * 0.5 + h * dx
    l = math.hypot(x, z)
    g, i, j, k = x + E - a, z - b, x - E - c, z - d
    det = g * k - i * j
    m, t = (i * a - g * b) / det, (k * c - j * d) / det
    la, le = (x * k - z * j) * m / l, (z * g - x * i) * t / l
    ba = (-z * k - x * j) * m / (l * l)
    be = (z * i + x * g) * t / (l * l)
    dl = la * va + le * ve
    db = ba * va + be * ve
    rate = db + wy
    return dict(l=l, angle=math.atan2(-x, z), la=la, le=le, ba=ba, be=be,
                dl=dl, rate=rate)


def load_gains():
    text = (USER / "gains.h").read_text(encoding="utf-8")
    body = text[text.index("{"):text.index("};")]
    rows = re.findall(r"\{([^{}]+)\}", body)
    gains = [[float(x.strip().rstrip("f")) for x in row.split(",")] for row in rows]
    assert len(gains) == 12 and all(len(r) == 4 for r in gains), "bad gains.h"
    return gains


GAIN = load_gains()


def poly(row, l):
    return ((row[0] * l + row[1]) * l + row[2]) * l + row[3]


def clip_out(raw):
    return [max(-CAPS[i], min(CAPS[i], raw[i])) for i in range(6)]


def expected_outputs(r30_out, leg, dx2=0.0, dx3=0.0, dyaw=0.0, yaw_zero=0.0,
                     dforce=0.0):
    """Predict FULL_DEMO raw output from the R30 zero-command output.

    Valid for first-step tests where the only changed LQR inputs are x[2]/x[3]
    and the only changed terms are yaw and leg force. R30 output must be
    unclipped, which is asserted by the caller.
    """
    l = leg["l"]
    g0 = [poly(GAIN[i], l) for i in range(6)]
    g1 = [poly(GAIN[6 + i], l) for i in range(6)]
    du0 = -(g0[2] * dx2 + g0[3] * dx3)
    du1 = -(g1[2] * dx2 + g1[3] * dx3)
    u0 = 0.5 * (r30_out[2] + r30_out[5])  # common wheel torque; yaw cancels
    raw = [0.0] * 6
    raw[0] = r30_out[0] + leg["la"] * dforce + leg["ba"] * du1
    raw[1] = r30_out[1] + leg["le"] * dforce + leg["be"] * du1
    raw[2] = u0 + du0 - (yaw_zero + dyaw)
    raw[3] = raw[0]
    raw[4] = raw[1]
    raw[5] = u0 + du0 + (yaw_zero + dyaw)
    return raw


def r30_yaw_term(yaw, wz):
    return max(-0.36, min(0.36, -0.40 * yaw - 0.115 * wz))


def full_yaw_term(yaw, wz, yawref, turn):
    return max(-0.36, min(0.36, -0.40 * (yaw - yawref) - 0.115 * (wz - turn)))


def max_diff(a, b):
    return max(abs(x - y) for x, y in zip(a, b))


def apply_wheel_caps(out):
    """Same per-wheel caps as R30 stand.c before motor_command()."""
    clipped = 0
    for idx, cap in ((2, 0.70), (5, 0.56)):
        if out[idx] > cap:
            out[idx] = cap
            clipped = 1
        if out[idx] < -cap:
            out[idx] = -cap
            clipped = 1
    return clipped


# ---------------------------------------------------------------------------
# A. Zero-command R30 vs FULL_DEMO comparison
# ---------------------------------------------------------------------------

def random_samples(count, seed, starting_safe=False, length_range=(0.115, 0.125)):
    rng = random.Random(seed)
    samples = []
    for _ in range(count):
        if starting_safe:
            length = rng.uniform(0.118, 0.122)
            theta, pitch, roll = (rng.uniform(-0.02, 0.02) for _ in range(3))
            hip_vel = [rng.uniform(-0.2, 0.2) for _ in range(4)]
            wheel_vel = [rng.uniform(-3.0, 3.0) for _ in range(2)]
            wx, wy, wz = (rng.uniform(-0.12, 0.12) for _ in range(3))
        else:
            length = rng.uniform(*length_range)
            theta, pitch, roll = (rng.uniform(-0.05, 0.05),
                                  rng.uniform(-0.045, 0.045),
                                  rng.uniform(-0.02, 0.02))
            hip_vel = [rng.uniform(-0.5, 0.5) for _ in range(4)]
            wheel_vel = [rng.uniform(-3.0, 3.0) for _ in range(2)]
            wx, wy, wz = (rng.uniform(-0.2, 0.2) for _ in range(3))
        samples.append(make_sample(length, theta, pitch, roll, hip_vel,
                                   wheel_vel,
                                   (rng.uniform(-1.0, 1.0), rng.uniform(-1.0, 1.0)),
                                   wx, wy, wz))
    return samples


def compare_single(r30, full, sample, starting=0):
    """Explicit R30 reference command {0, 0, 0.120, 0} vs R30 and FULL_DEMO."""
    c30, cf = r30.new_ctl(), full.new_ctl()
    ret30, out30 = c30.step(sample, 0.0, 0.0, R30_LEG, 0.0, starting=starting)
    retf, outf = cf.step(sample, 0.0, 0.0, R30_LEG, 0.0, starting=starting)
    assert ret30 == 1 and retf == 1, ("rejected", starting, ret30, retf)
    assert cf.get("motion_used") == 0, "zero command must not latch motion_used"
    fields = {}
    for name in COMMON_FIELDS:
        fields[name] = abs(c30.get(name) - cf.get(name))
    for idx in (0, 1):
        fields["length%d" % idx] = abs(c30.get("length", idx) - cf.get("length", idx))
    return max_diff(out30, outf), fields


def test_zero_random(r30, full, off_lib):
    print(BAR)
    print("A. Zero-command R30 equivalence: explicit MotionCmd{0,0,0.120,0}")
    print(BAR)

    samples = random_samples(48, seed=20261216)
    worst = 0.0
    field_worst = {k: 0.0 for k in COMMON_FIELDS + ["length0", "length1"]}
    for sample in samples:
        e, fields = compare_single(r30, full, sample, starting=0)
        worst = max(worst, e)
        for k, v in fields.items():
            field_worst[k] = max(field_worst[k], v)
    print("48 random running states (leg 115..125 mm, pitch/roll/theta, hip/wheel rates):")
    print("  max |R30 - FULL_DEMO| raw torque : %.3e N m" % worst)
    print("  max internal field difference    : %.3e" % max(field_worst.values()))
    assert worst < TOL_ZERO, worst
    assert max(field_worst.values()) < TOL_FIELD, field_worst

    # New nominal height: R30 still accepts 145..153 mm (<155 mm R30 window),
    # so explicit leg=0.120 must remain bit-identical at the new stance.
    height = random_samples(8, seed=150, length_range=(0.145, 0.153))
    worst_height = 0.0
    height_fields = {k: 0.0 for k in COMMON_FIELDS + ["length0", "length1"]}
    for sample in height:
        e, fields = compare_single(r30, full, sample, starting=0)
        worst_height = max(worst_height, e)
        for k, v in fields.items():
            height_fields[k] = max(height_fields[k], v)
    print("8 new-height states (leg 145..153 mm, explicit leg=0.120):")
    print("  max |R30 - FULL_DEMO| raw torque : %.3e N m" % worst_height)
    print("  max internal field difference    : %.3e" % max(height_fields.values()))
    assert worst_height < TOL_ZERO, worst_height
    assert max(height_fields.values()) < TOL_FIELD, height_fields

    safe = random_samples(8, seed=555, starting_safe=True)
    worst_start = 0.0
    for sample in safe:
        e, _ = compare_single(r30, full, sample, starting=1)
        worst_start = max(worst_start, e)
    print("8 starting-frame states (starting=1, envelope active):")
    print("  max |R30 - FULL_DEMO| raw torque : %.3e N m" % worst_start)
    assert worst_start < TOL_ZERO, worst_start

    if off_lib is not None:
        worst_off = 0.0
        for sample in samples + height + safe:
            c30, coff = r30.new_ctl(), off_lib.new_ctl()
            _, o30 = c30.step(sample, 0.0, 0.0, R30_LEG, 0.0, starting=0)
            _, ooff = coff.step(sample, 0.0, 0.0, R30_LEG, 0.0, starting=0)
            worst_off = max(worst_off, max_diff(o30, ooff))
        print("Controller built WITHOUT FULL_DEMO vs R30 (64 states, explicit 0.120):")
        print("  max torque difference            : %.3e N m" % worst_off)
        assert worst_off < TOL_ZERO, worst_off
        return worst, worst_height, worst_start, worst_off
    return worst, worst_height, worst_start, None


def test_null_default(r30, full):
    """NULL now means speed=0, turn=0, leg=MOTION_LEG_CENTER (0.150), rate=0."""
    print(BAR)
    print("A2. NULL/default command: leg_cmd = 0.150 (MOTION_LEG_CENTER)")
    print(BAR)
    for label, length in (("120 mm stance", R30_LEG), ("150 mm stance", LEG_CENTER)):
        s = upright_sample(length)
        leg = leg_solve(s[0], s[1])
        c30, c120 = r30.new_ctl(), full.new_ctl()
        ret30, o30 = c30.step(s, 0.0, 0.0, R30_LEG, 0.0, starting=0)
        ret120, o120 = c120.step(s, 0.0, 0.0, R30_LEG, 0.0, starting=0)
        assert ret30 == 1 and ret120 == 1
        assert max_diff(o30, o120) < TOL_ZERO
        assert c120.get("motion_used") == 0

        cnull, c150 = full.new_ctl(), full.new_ctl()
        retn, on = cnull.step(s, null=True)
        ret150, o150 = c150.step(s, 0.0, 0.0, LEG_CENTER, 0.0, starting=0)
        assert retn == 1 and ret150 == 1
        assert max_diff(on, o150) < TOL_ZERO, (label, on, o150)
        assert cnull.get("motion_used") == 0 and c150.get("motion_used") == 0
        assert abs(cnull.get("leg_cmd") - LEG_CENTER) < 1e-6
        assert abs(cnull.get("speed_cmd")) < 1e-9
        assert abs(cnull.get("turn_cmd")) < 1e-9
        assert abs(cnull.get("leg_rate")) < 1e-9
        assert abs(cnull.get("iref")) < 1e-9 and abs(cnull.get("yawref")) < 1e-9

        force_r30 = max(0.0, min(45.0, GRAV_TERM + 850 * (R30_LEG - leg["l"])
                                  - 38 * leg["dl"]))
        force_new = max(0.0, min(45.0, GRAV_TERM + 850 * (LEG_CENTER - leg["l"])
                                  + 38 * (0.0 - leg["dl"])))
        raw = expected_outputs(o30, leg, dforce=force_new - force_r30)
        exp = clip_out(raw)
        err = max_diff(on, exp)
        diff_r30 = max_diff(on, o30)
        print("%s (l=%.6f m):" % (label, leg["l"]))
        print("  force: R30(0.120)=%.3f N -> NULL(0.150)=%.3f N (dF=%+.3f N)" %
              (force_r30, force_new, force_new - force_r30))
        print("  NULL out   = " + " ".join("%+.5f" % v for v in on))
        print("  explicit150= " + " ".join("%+.5f" % v for v in o150))
        print("  R30(0.120) = " + " ".join("%+.5f" % v for v in o30))
        print("  max |NULL - explicit 0.150| = %.3e; |NULL - closed-form| = %.3e N m" %
              (max_diff(on, o150), err))
        print("  |NULL - R30 explicit 0.120| = %.3e N m (now intentionally nonzero)" %
              diff_r30)
        assert err < TOL_DERIVED, err
        assert diff_r30 > 1e-2, diff_r30

        if abs(length - LEG_CENTER) < 1e-9:
            # First-frame envelope must accept the new 150 mm stance.
            cs30, cs120, csn = r30.new_ctl(), full.new_ctl(), full.new_ctl()
            rs30, os30 = cs30.step(s, 0.0, 0.0, R30_LEG, 0.0, starting=1)
            rs120, os120 = cs120.step(s, 0.0, 0.0, R30_LEG, 0.0, starting=1)
            rsn, osn = csn.step(s, null=True, starting=1)
            assert rs30 == 1 and rs120 == 1 and rsn == 1
            assert max_diff(os30, os120) < TOL_ZERO
            assert max_diff(osn, on) < TOL_ZERO
            assert cs120.get("motion_used") == 0 and csn.get("motion_used") == 0
            assert abs(csn.get("leg_cmd") - LEG_CENTER) < 1e-6
            print("  starting=1 at 150 mm: accepted by R30 and FULL; "
                  "NULL leg_cmd=0.150, outputs match starting=0")

    # 160 mm leg command at the 150 mm stance: force feed-forward without
    # joint saturation (R30 baseline uses 0.120 -> force 0 N there).
    s150 = upright_sample(LEG_CENTER)
    leg150 = leg_solve(s150[0], s150[1])
    c30_150 = r30.new_ctl()
    _, o30_150 = c30_150.step(s150, 0.0, 0.0, R30_LEG, 0.0, starting=0)
    c160 = full.new_ctl()
    ret160, o160 = c160.step(s150, 0.0, 0.0, LEG_MAX, 0.0, starting=0)
    assert ret160 == 1
    assert c160.get("motion_used") == 0
    assert abs(c160.get("leg_cmd") - LEG_MAX) < 1e-6
    force_r30_150 = max(0.0, min(45.0, GRAV_TERM + 850 * (R30_LEG - leg150["l"])))
    force_160 = max(0.0, min(45.0, GRAV_TERM + 850 * (LEG_MAX - leg150["l"])))
    raw160 = expected_outputs(o30_150, leg150, dforce=force_160 - force_r30_150)
    exp160 = clip_out(raw160)
    err160 = max_diff(o160, exp160)
    print("leg=0.160 m at 150 mm stance: force=%.3f N (R30 0.120 baseline force=%.3f N)" %
          (force_160, force_r30_150))
    print("  out = " + " ".join("%+.5f" % v for v in o160) +
          "; max |FULL - closed-form| = %.3e N m" % err160)
    assert err160 < TOL_DERIVED, err160
    assert all(math.isfinite(v) for v in o160)
    assert all(abs(o160[i]) <= CAPS[i] + 1e-6 for i in range(6)), o160
    assert abs(o160[0]) < 2.0 - 1e-3 and abs(o160[1]) < 2.0 - 1e-3, o160


# ---------------------------------------------------------------------------
# B. Motion-command control-law checks
# ---------------------------------------------------------------------------

def upright_sample(length=0.120):
    return make_sample(length, 0.0, 0.0, 0.0)


def test_motion_commands(r30, full):
    print(BAR)
    print("B. Motion command effects (speed / turn / leg / limits / sanitising)")
    print(BAR)
    s = upright_sample()
    leg = leg_solve(s[0], s[1])
    l = leg["l"]

    # --- baseline: R30 explicit 120; FULL explicit 120 must match R30 ---
    c30 = r30.new_ctl()
    ret30, out0 = c30.step(s, 0.0, 0.0, R30_LEG, 0.0)
    assert ret30 == 1
    assert all(abs(v) < 1e-9 for v in out0[2:3] + out0[5:6])  # upright: wheels idle
    c0 = full.new_ctl()
    ret0, outf0 = c0.step(s, 0.0, 0.0, R30_LEG, 0.0)
    assert ret0 == 1
    assert max_diff(out0, outf0) < TOL_ZERO
    assert c0.get("motion_used") == 0
    # NULL/default is now leg=0.150, equal to explicit 0.150, NOT R30 0.120.
    c150 = full.new_ctl()
    ret150, out150 = c150.step(s, 0.0, 0.0, LEG_CENTER, 0.0)
    cnull = full.new_ctl()
    retn, outn = cnull.step(s, null=True)
    assert ret150 == 1 and retn == 1
    assert max_diff(outn, out150) < TOL_ZERO
    assert c150.get("motion_used") == 0 and cnull.get("motion_used") == 0
    print("Baseline upright R30 explicit leg=0.120: out = " +
          " ".join("%+.4f" % v for v in out0) + " N m")
    print("FULL NULL / explicit leg=0.150:     out = " +
          " ".join("%+.4f" % v for v in outn) + " N m")
    assert max_diff(outn, out0) > 1e-2  # 0.150 no longer matches R30 0.120
    assert abs(cnull.get("speed_cmd")) < 1e-9
    assert abs(cnull.get("turn_cmd")) < 1e-9
    assert abs(cnull.get("leg_cmd") - LEG_CENTER) < 1e-6
    assert abs(cnull.get("leg_rate")) < 1e-9
    assert abs(cnull.get("iref")) < 1e-9 and abs(cnull.get("yawref")) < 1e-9
    print("NULL command defaults: speed=0 turn=0 leg=0.150 rate=0 -> OK")

    # --- speed command: iref, x[3] weight, LQR delta, 3.0 m/s saturation ---
    speed = 0.5
    cs = full.new_ctl()
    rets, outs = cs.step(s, speed, 0.0, 0.120, 0.0)
    assert rets == 1
    assert cs.get("motion_used") == 1, "speed command must latch motion_used"
    iref = cs.get("iref")
    exp_iref = speed * DT
    assert abs(iref - exp_iref) < 1e-7, (iref, exp_iref)
    assert abs(cs.get("speed_cmd") - speed) < 1e-6
    # first step: blend=0, trim=0, near_origin=0, path unchanged (speed=0) =>
    # x[2] = -iref, x[3] = -0.95*speed, all other x equal to R30 zero command.
    dx2 = -iref
    dx3 = -0.95 * speed
    raw = expected_outputs(out0, leg, dx2=dx2, dx3=dx3)
    exp = clip_out(raw)
    err = max_diff(outs, exp)
    print("Speed command +%.2f m/s (first step):" % speed)
    print("  iref = %.6f m (expected %.6f, +%.3f mm/step)" % (iref, exp_iref, speed * DT * 1000))
    print("  x[3] bias = -0.95*%.2f = %+.3f m/s; predicted output delta from R30:" % (speed, dx3))
    print("  out(FULL) = " + " ".join("%+.5f" % v for v in outs))
    print("  out(R30)  = " + " ".join("%+.5f" % v for v in out0))
    print("  out(pred) = " + " ".join("%+.5f" % v for v in exp))
    print("  max |FULL - closed-form prediction| = %.3e N m" % err)
    assert err < TOL_DERIVED, err

    # 100-step speed command: iref integrates speed*DT, path/speed follow R30.
    c30_100, cf_100 = r30.new_ctl(), full.new_ctl()
    for _ in range(100):
        r30_ok, _ = c30_100.step(s, 0.0, 0.0, 0.120, 0.0)
        full_ok, _ = cf_100.step(s, speed, 0.0, 0.120, 0.0)
        assert r30_ok == 1 and full_ok == 1
    assert abs(cf_100.get("iref") - 100 * speed * DT) < 1e-6
    assert abs(c30_100.get("path") - cf_100.get("path")) < 1e-6
    assert abs(c30_100.get("speed") - cf_100.get("speed")) < 1e-6
    print("  100 steps at %.2f m/s: iref=%.4f m, path/speed match R30; OK" %
          (speed, cf_100.get("iref")))

    # 3.0 m/s from rest: x[3] = -2.85 -> wheel demand exceeds 0.60 cap.
    cs3 = full.new_ctl()
    ret3, out3 = cs3.step(s, 3.0, 0.0, 0.120, 0.0)
    assert ret3 == 1
    assert cs3.get("motion_used") == 1
    assert abs(cs3.get("iref") - 3.0 * DT) < 1e-7
    assert abs(cs3.get("speed_cmd") - 3.0) < 1e-6
    raw3 = expected_outputs(out0, leg, dx2=-3.0 * DT, dx3=-0.95 * 3.0)
    exp3 = clip_out(raw3)
    err3 = max_diff(out3, exp3)
    print("Speed command +3.00 m/s from rest (first step):")
    print("  raw predicted = " + " ".join("%+.4f" % v for v in raw3))
    print("  clipped predict= " + " ".join("%+.4f" % v for v in exp3))
    print("  measured       = " + " ".join("%+.4f" % v for v in out3))
    at_cap = (abs(out3[2] + 0.60) < 1e-5 and abs(out3[5] + 0.60) < 1e-5)
    print("  max error = %.3e N m; both wheel outputs at -0.60 cap: %s" %
          (err3, at_cap))
    assert err3 < TOL_DERIVED, err3
    assert at_cap, out3

    # --- turn command: yawref and left/right differential ---
    turn = 0.5
    ct_ = full.new_ctl()
    rett, outt = ct_.step(s, 0.0, turn, 0.120, 0.0)
    assert rett == 1
    assert ct_.get("motion_used") == 1
    yawref = ct_.get("yawref")
    assert abs(yawref - turn * DT) < 1e-7
    yaw0 = c30.get("yaw")
    yaw_zero = r30_yaw_term(yaw0, s[16])
    yaw_full = full_yaw_term(yaw0, s[16], yawref, turn)
    dyaw = yaw_full - yaw_zero
    rawt = expected_outputs(out0, leg, dyaw=dyaw, yaw_zero=yaw_zero)
    expt = clip_out(rawt)
    errt = max_diff(outt, expt)
    print("Turn command +%.2f rad/s (first step):" % turn)
    print("  yawref = %.6f rad; yaw term %.5f -> %.5f rad (limit 0.36)" %
          (yawref, yaw_zero, yaw_full))
    print("  wheels: LW %.5f RW %.5f, diff RW-LW = %+.5f (2*dyaw = %+.5f)" %
          (outt[2], outt[5], outt[5] - outt[2], 2 * dyaw))
    print("  joint outputs unchanged: max |delta| = %.3e" %
          max(abs(outt[i] - out0[i]) for i in (0, 1, 3, 4)))
    print("  max |FULL - closed-form prediction| = %.3e N m" % errt)
    assert errt < TOL_DERIVED, errt
    assert outt[5] - outt[2] > 0.05  # clear left/right differential
    assert max(abs(outt[i] - out0[i]) for i in (0, 1, 3, 4)) < 1e-6

    # turn with existing yaw (yaw=0.8 rad) and large rate
    c30y, cfy = r30.new_ctl(), full.new_ctl()
    c30y.set("yaw", 0.8)
    cfy.set("yaw", 0.8)
    _, outy0 = c30y.step(s, 0.0, 0.0, 0.120, 0.0)
    _, outy = cfy.step(s, 0.0, 1.5, 0.120, 0.0)
    yaw_after0 = c30y.get("yaw")
    yaw_zero_y = r30_yaw_term(yaw_after0, s[16])
    yawref_y = cfy.get("yawref")
    yaw_full_y = full_yaw_term(yaw_after0, s[16], yawref_y, 1.5)
    rawy = expected_outputs(outy0, leg, dyaw=yaw_full_y - yaw_zero_y,
                            yaw_zero=yaw_zero_y)
    expy = clip_out(rawy)
    erry = max_diff(outy, expy)
    print("Turn from yaw=0.8 rad with turn=+1.5 rad/s:")
    print("  yaw term %.5f -> %.5f; wheel diff %+.5f (expected %+.5f)" %
          (yaw_zero_y, yaw_full_y, outy[5] - outy[2],
           (outy0[5] - outy0[2]) + 2 * (yaw_full_y - yaw_zero_y)))
    assert erry < TOL_DERIVED, erry

    # yaw limit: yaw=0.85 rad, turn=-1.5 -> yaw term must clamp to -0.36
    c30z, cfz = r30.new_ctl(), full.new_ctl()
    c30z.set("yaw", 0.85)
    cfz.set("yaw", 0.85)
    _, outz0 = c30z.step(s, 0.0, 0.0, 0.120, 0.0)
    _, outz = cfz.step(s, 0.0, -1.5, 0.120, 0.0)
    yaw_after_z = c30z.get("yaw")
    yaw_zero_z = r30_yaw_term(yaw_after_z, s[16])
    yaw_full_z = full_yaw_term(yaw_after_z, s[16], cfz.get("yawref"), -1.5)
    assert abs(yaw_full_z + 0.36) < 1e-7 and abs(yaw_zero_z - (-0.34)) < 1e-6
    rawz = expected_outputs(outz0, leg, dyaw=yaw_full_z - yaw_zero_z,
                            yaw_zero=yaw_zero_z)
    expz = clip_out(rawz)
    errz = max_diff(outz, expz)
    print("Yaw limit: yaw=0.85, turn=-1.5 -> yaw term clamped to %.5f (R30 %.5f)" %
          (yaw_full_z, yaw_zero_z))
    print("  wheels LW %.5f RW %.5f; max prediction error %.3e N m" %
          (outz[2], outz[5], errz))
    assert errz < TOL_DERIVED, errz

    # --- leg command: force delta, saturation at 2.0 N m, no NaN ---
    base_force = GRAV_TERM + 850 * (0.120 - l) - 38 * leg["dl"]
    print("Leg command checks (l = %.6f m, force@120mm = %.3f N):" % (l, base_force))
    for leg_cmd, rate_cmd in ((0.105, 0.0), (0.130, 0.0), (0.145, 0.0),
                              (0.160, 0.0), (0.120, 0.07)):
        cl = full.new_ctl()
        retl, outl = cl.step(s, 0.0, 0.0, leg_cmd, rate_cmd)
        assert retl == 1
        assert cl.get("motion_used") == 0, "leg-only command must stay in standstill mode"
        assert abs(cl.get("leg_cmd") - leg_cmd) < 1e-6
        assert abs(cl.get("leg_rate") - rate_cmd) < 1e-6
        force = base_force + 850 * (leg_cmd - l) + 38 * (rate_cmd - leg["dl"])
        force = max(0.0, min(45.0, force))
        dforce = force - base_force
        raw = expected_outputs(out0, leg, dforce=dforce)
        exp = clip_out(raw)
        err = max_diff(outl, exp)
        finite = all(math.isfinite(v) for v in outl)
        inside = all(abs(outl[i]) <= CAPS[i] + 1e-6 for i in range(6))
        print("  leg=%.3f m rate=%+.2f m/s -> force=%6.2f N (dF=%+6.2f N), "
              "LA=%+.4f LE=%+.4f, max err=%.2e, finite=%s, within caps=%s" %
              (leg_cmd, rate_cmd, force, dforce, outl[0], outl[1], err, finite, inside))
        assert err < TOL_DERIVED, err
        assert finite and inside
        if leg_cmd in (0.145, 0.160):
            assert abs(outl[0] + 2.0) < 1e-6 and abs(outl[1] - 2.0) < 1e-6, outl
            if leg_cmd == 0.160:
                assert abs(force - 45.0) < 1e-6
                print("    -> force clamped at 45 N; joints saturate at +/-2.00 N m")
            else:
                print("    -> joint force saturates at +/-2.00 N m as predicted")
    assert all(abs(v) <= CAPS[i] + 1e-6 for i, v in enumerate(outl))

    # --- invalid / zero leg and NaN sanitising ---
    cases = [
        ("leg=0", dict(speed=0.0, turn=0.0, leg=0.0, rate=0.0)),
        ("leg=0.100 (below 0.105 min)", dict(speed=0.0, turn=0.0, leg=0.100, rate=0.0)),
        ("leg=0.161 (above 0.160 max)", dict(speed=0.0, turn=0.0, leg=0.161, rate=0.0)),
        ("leg=0.200 (out of range)", dict(speed=0.0, turn=0.0, leg=0.200, rate=0.0)),
        ("NaN speed/turn/leg_rate + leg=0", dict(speed=float("nan"), turn=float("nan"),
                                                 leg=0.0, rate=float("nan"))),
    ]
    for label, kw in cases:
        cb = full.new_ctl()
        retb, outb = cb.step(s, **kw)
        assert retb == 1
        assert cb.get("motion_used") == 0
        assert abs(cb.get("leg_cmd") - LEG_CENTER) < 1e-6
        assert abs(cb.get("speed_cmd")) < 1e-9 and abs(cb.get("turn_cmd")) < 1e-9
        assert abs(cb.get("leg_rate")) < 1e-9
        assert max_diff(outb, out150) < TOL_ZERO, (label, outb)
        print("  %-38s -> leg_cmd=0.150, outputs match explicit 0.150" % label)

    # all outputs finite and capped in every motion case above
    for label, outs in (("speed 0.5", outs), ("speed 3.0", out3), ("turn 0.5", outt),
                        ("turn 1.5/yaw", outy), ("turn -1.5/yaw", outz)):
        assert all(math.isfinite(v) for v in outs), label
        assert all(abs(outs[i]) <= CAPS[i] + 1e-6 for i in range(6)), label
    print("All motion outputs finite and inside 2.0/0.60 N m caps: OK")
    print("  NOTE: FIXED_R24 is not in R30's define set (withdrawn in R26);")
    print("        the deadband block is compiled out and was left untouched.")


# ---------------------------------------------------------------------------
# C. R30 station-keeping corrections (near_origin / crawl / trim)
# ---------------------------------------------------------------------------

def test_stationkeeping(r30, full):
    print(BAR)
    print("C. R5: standstill parity, post-motion near_origin/crawl, trim, assist, load")
    print(BAR)
    s = upright_sample()

    def seeded(lib, load_mag, load=0.06, path=0.0, speed=0.05, crawl=0.05, trim=0.0):
        c = lib.new_ctl()
        c.set("settle", 1.0)
        c.set("initialized", 0)
        c.set("path", path)
        c.set("speed", speed)
        c.set("crawl", crawl)
        c.set("load", load)
        c.set("load_magnitude", load_mag)
        c.set("trim", trim)
        c.set("yaw", 0.0)
        return c

    # high load magnitude -> near_origin should reach 1.0; low -> 0.
    hi30, hiF = seeded(r30, 0.060), seeded(full, 0.060)
    lo30, loF = seeded(r30, 0.010), seeded(full, 0.010)
    r30h, o30h = hi30.step(s, 0.0, 0.0, 0.120, 0.0)
    rfH, ofH = hiF.step(s, 0.0, 0.0, 0.120, 0.0)
    r30l, o30l = lo30.step(s, 0.0, 0.0, 0.120, 0.0)
    rfL, ofL = loF.step(s, 0.0, 0.0, 0.120, 0.0)
    assert r30h == rfH == r30l == rfL == 1
    assert hiF.get("motion_used") == 0 and loF.get("motion_used") == 0

    near_hi30, near_hiF = hi30.get("near_origin"), hiF.get("near_origin")
    near_lo30, near_loF = lo30.get("near_origin"), loF.get("near_origin")
    print("Forced loaded state (load=0.06, load_magnitude=0.06, settle=1, crawl=0.05):")
    print("  near_origin R30=%.6f FULL=%.6f (expected 1.0)" % (near_hi30, near_hiF))
    print("  outputs R30 = " + " ".join("%+.5f" % v for v in o30h))
    print("  outputs FULL= " + " ".join("%+.5f" % v for v in ofH))
    print("  max |R30-FULL| torque = %.3e; fields: trim %.3e crawl %.3e comp %.3e" %
          (max_diff(o30h, ofH), abs(hi30.get("trim") - hiF.get("trim")),
           abs(hi30.get("crawl") - hiF.get("crawl")),
           abs(hi30.get("compensation") - hiF.get("compensation"))))
    assert abs(near_hi30 - 1.0) < 1e-6 and abs(near_hiF - 1.0) < 1e-6
    assert max_diff(o30h, ofH) < TOL_ZERO
    assert abs(hi30.get("compensation") - hiF.get("compensation")) < TOL_FIELD
    assert abs(hi30.get("crawl") - hiF.get("crawl")) < TOL_FIELD
    assert abs(hi30.get("trim") - hiF.get("trim")) < TOL_FIELD

    print("Same state with load_magnitude=0.01 (near_origin disabled):")
    print("  near_origin R30=%.6f FULL=%.6f (expected 0.0)" % (near_lo30, near_loF))
    print("  outputs R30 = " + " ".join("%+.5f" % v for v in o30l))
    print("  outputs FULL= " + " ".join("%+.5f" % v for v in ofL))
    print("  max |R30-FULL| torque = %.3e; hi-vs-lo output delta = %.3e" %
          (max_diff(o30l, ofL), max_diff(o30l, o30h)))
    assert abs(near_lo30) < 1e-9 and abs(near_loF) < 1e-9
    assert max_diff(o30l, ofL) < TOL_ZERO
    assert max_diff(o30l, o30h) > 1e-3, "near_origin had no effect?"
    assert abs(hi30.get("compensation") - 0.042) < 1e-4  # (0.95-0.25)*0.06
    assert abs(lo30.get("compensation") - 0.057) < 1e-4  # 0.95*0.06

    # trim learning at rest vs frozen while moving
    def trim_case(lib, speed=0.0, turn=0.0):
        c = lib.new_ctl()
        c.set("path", 0.020)
        c.set("trim", 0.0)
        c.set("initialized", 0)
        c.set("settle", 0.0)
        ret, out = c.step(s, speed, turn, 0.120, 0.0)
        assert ret == 1
        c.sent(1.0, 0)
        return c, out

    t30, _ = trim_case(r30)
    tF0, _ = trim_case(full)
    tFv, _ = trim_case(full, speed=0.5)
    tFt, _ = trim_case(full, turn=0.5)
    print("Trim learning (path=0.020 m, ramp=1, unclipped):")
    print("  zero cmd: R30 trim=%.3e, FULL trim=%.3e (expected +8.0e-06)" %
          (t30.get("trim"), tF0.get("trim")))
    print("  FULL speed=0.5: trim=%.3e (frozen); turn=0.5: trim=%.3e (frozen)" %
          (tFv.get("trim"), tFt.get("trim")))
    assert abs(t30.get("trim") - 8.0e-6) < 2e-7
    assert abs(tF0.get("trim") - 8.0e-6) < 2e-7
    assert abs(t30.get("trim") - tF0.get("trim")) < 1e-9
    assert abs(tFv.get("trim")) < 1e-12
    assert abs(tFt.get("trim")) < 1e-12
    assert abs(tFv.get("iref") - 0.5 * DT) < 1e-7
    assert tF0.get("motion_used") == 0
    assert tFv.get("motion_used") == 1 and tFt.get("motion_used") == 1
    print("  -> near_origin, crawl term and trim learning all active and equal at rest;")
    print("     trim learning frozen while |speed_cmd| or |turn_cmd| > STILL threshold.")

    # R5: motion_used still latches (x[2]=clip(path-iref,0.40), trim=0, no
    # 2.3x/fixed_position), but near_origin/crawl/fixed_assist/fixed_load
    # compensation are R30's real-hardware stabilisers and are active whenever
    # the command is still.  After stopping away from the origin, near_origin
    # therefore re-engages relative to path-iref while x[2]/trim stay in
    # motion-mode form.
    drive = full.new_ctl()
    move_sample = make_sample(0.120, 0.0, 0.0, 0.0,
                              wheel_vel=(1.0 / 0.034 / 2.0,) * 2)
    for _ in range(1600):  # 3.2 s at 1.0 m/s -> blend=1, path/iref ~3.2 m
        retm, _ = drive.step(move_sample, 1.0, 0.0, 0.120, 0.0, starting=0)
        assert retm == 1
    path_far, iref_far = drive.get("path"), drive.get("iref")
    assert path_far > 1.5 and abs(path_far - iref_far) < 2e-3, (path_far, iref_far)
    assert drive.get("motion_used") == 1
    snap = drive.clone()

    def rel_case(offset, motion_used=1, load_mag=0.06, seed_trim=0.0):
        c = snap.clone()
        c.set("motion_used", motion_used)
        c.set("path", iref_far + offset)
        c.set("speed", 0.02)
        c.set("settle", 1.0)
        c.set("initialized", 0)
        c.set("load", 0.06)
        c.set("load_magnitude", load_mag)
        c.set("crawl", 0.05)
        c.set("trim", seed_trim)
        ret, out = c.step(s, 0.0, 0.0, 0.120, 0.0, starting=0)
        assert ret == 1
        return c, out

    near_case, near_out = rel_case(0.010)
    near_off, near_off_out = rel_case(0.010, load_mag=0.010)
    far_case, far_out = rel_case(0.080)
    leg_stand, leg_stand_out = rel_case(0.010, motion_used=0)
    trim_clear_case, trim_clear_out = rel_case(0.010, seed_trim=0.05)
    trim_clear_case.sent(1.0, 0)  # fixed_sent must not learn trim with motion_used=1

    r30_far = r30.new_ctl()
    r30_far.set("path", path_far)
    r30_far.set("speed", 0.02)
    r30_far.set("settle", 1.0)
    r30_far.set("initialized", 0)
    r30_far.set("load", 0.06)
    r30_far.set("load_magnitude", 0.06)
    r30_far.set("crawl", 0.05)
    r30_far.set("trim", 0.0)
    retrf, out_r30_far = r30_far.step(s, 0.0, 0.0, 0.120, 0.0, starting=0)
    assert retrf == 1
    print("R5 after driving to path=iref=%.3f m, command back to zero (still):" % path_far)
    print("  FULL motion_used=1, path-iref=%+.3f m: near_origin=%.6f trim=%.3e "
          "comp=%.5f" %
          (near_case.get("path") - near_case.get("iref"),
           near_case.get("near_origin"), near_case.get("trim"),
           near_case.get("compensation")))
    print("  FULL motion_used=1, path-iref=%+.3f m, load_mag=0.010: near_origin=%.6f "
          "comp=%.5f" %
          (near_off.get("path") - near_off.get("iref"),
           near_off.get("near_origin"), near_off.get("compensation")))
    print("  FULL motion_used=1, path-iref=%+.3f m: near_origin=%.6f trim=%.3e" %
          (far_case.get("path") - far_case.get("iref"),
           far_case.get("near_origin"), far_case.get("trim")))
    print("  FULL legacy motion_used=0, path-iref=%+.3f m: near_origin=%.6f "
          "(fixed_position path; output differs %.3e N m)" %
          (leg_stand.get("path") - leg_stand.get("iref"),
           leg_stand.get("near_origin"), max_diff(near_out, leg_stand_out)))
    print("  FULL motion_used=1, seeded trim=0.05 -> trim=%.3e after step+sent" %
          trim_clear_case.get("trim"))
    print("  R30  |path|=%.3f m: near_origin=%.6f (absolute, origin-based)" %
          (abs(r30_far.get("path")), r30_far.get("near_origin")))
    print("  leg-only/zero commands never latch motion_used: hi/lo/trim-zero all 0")
    assert near_case.get("motion_used") == 1 and far_case.get("motion_used") == 1
    assert near_case.get("near_origin") > 0.95, near_case.get("near_origin")
    assert abs(near_off.get("near_origin")) < 1e-9
    assert far_case.get("near_origin") < 1e-9
    assert near_case.get("trim") < 1e-12 and far_case.get("trim") < 1e-12
    assert abs(near_case.get("compensation") - 0.042) < 1e-4  # (0.95-0.25)*0.06
    assert abs(near_off.get("compensation") - 0.057) < 1e-4  # 0.95*0.06
    assert max_diff(near_out, near_off_out) > 1e-3, "near_origin/crawl had no output effect"
    assert abs(leg_stand.get("near_origin") - 1.0) < 1e-6
    assert leg_stand.get("motion_used") == 0
    assert abs(trim_clear_case.get("trim")) < 1e-12
    assert r30_far.get("near_origin") < 1e-9
    # x[2] remains clip(path-iref,0.40) with motion_used=1: seeded trim is
    # cleared and does not change x[2]/output.
    assert max_diff(near_out, trim_clear_out) < 1e-9
    # motion_used=1 still uses clip(path-iref,0.40); legacy motion_used=0 still
    # uses fixed_position (2.3x/near_origin/trim), so the same state differs.
    assert max_diff(near_out, leg_stand_out) > 1e-2
    print("  -> R5: motion_used=1 keeps x[2]=clip(path-iref,0.40) and trim=0,")
    print("     while near_origin/crawl/fixed_load comp re-engage once still;")
    print("     legacy motion_used=0 still uses fixed_position (2.3x) for x[2].")

    # fixed_assist: R5 keeps R30's assist active in pure standstill (parity)
    # and in motion mode (same law applied to the same out/state).
    def still_assist(lib):
        c = lib.new_ctl()
        c.set("settle", 1.0)
        c.set("initialized", 0)
        c.set("path", 0.0)
        c.set("speed", 0.05)
        c.set("crawl", 0.05)
        c.set("load", 0.06)
        c.set("load_magnitude", 0.06)
        c.set("trim", 0.0)
        c.set("yaw", 0.0)
        ret, out = c.step(s, 0.0, 0.0, 0.120, 0.0)
        assert ret == 1
        before = list(out)
        c.assist(s)
        after = [float(c.out[i]) for i in range(6)]
        return c, before, after

    a30, b30, a30_out = still_assist(r30)
    aF, bF, aF_out = still_assist(full)
    d30 = [a30_out[i] - b30[i] for i in range(6)]
    dF = [aF_out[i] - bF[i] for i in range(6)]
    print("fixed_assist in pure standstill (motion_used=0):")
    print("  R30  assist delta = " + " ".join("%+.5f" % v for v in d30))
    print("  FULL assist delta = " + " ".join("%+.5f" % v for v in dF))
    print("  max |delta R30-FULL| = %.3e; max |delta| = %.3e N m" %
          (max_diff(d30, dF), max(abs(v) for v in dF)))
    assert aF.get("motion_used") == 0
    assert max_diff(b30, bF) < TOL_ZERO, "standstill pre-assist outputs differ"
    assert max(abs(v) for v in dF) > 1e-3, "standstill assist did not act"
    assert max_diff(d30, dF) < TOL_ZERO, (d30, dF)
    assert max(abs(aF.get("assist_state", i)) for i in (0, 1)) > 1e-4

    # R5 restores fixed_assist in motion mode: it must act on out and match
    # R30's assist law on the same out/initial state (speed=0 so the R29 blend
    # damper factor is 1; request/rolling start at 0 in both controllers).
    cM = full.new_ctl()
    ret, out_m = cM.step(s, 0.5, 0.0, 0.120, 0.0)  # latches motion_used
    assert ret == 1 and cM.get("motion_used") == 1
    before = [float(cM.out[i]) for i in range(6)]
    cM.assist(s)
    after = [float(cM.out[i]) for i in range(6)]
    dF = [after[i] - before[i] for i in range(6)]
    cR = r30.new_ctl()
    for i in range(6):
        cR.out[i] = before[i]
    cR.assist(s)
    d30 = [float(cR.out[i]) - before[i] for i in range(6)]
    state_after = {name: max(abs(cM.get(name, i)) for i in (0, 1))
                   for name in ("request", "assist_state", "slow_speed", "rolling")}
    print("fixed_assist in motion mode (speed_cmd=0.5, motion_used=1):")
    print("  R30  assist delta = " + " ".join("%+.5f" % v for v in d30))
    print("  FULL assist delta = " + " ".join("%+.5f" % v for v in dF))
    print("  max |delta R30-FULL| = %.3e; max |delta| = %.3e N m" %
          (max_diff(d30, dF), max(abs(v) for v in dF)))
    print("  state after: " + ", ".join("%s=%.4f" % (k, v)
                                        for k, v in state_after.items()))
    assert max_diff(d30, dF) < TOL_ZERO, (d30, dF)
    assert max(abs(v) for v in dF) > 1e-3, "motion-mode assist did not act"
    assert state_after["request"] > 1e-4
    assert state_after["assist_state"] > 1e-4
    print("  -> assist active in motion mode and identical to R30's assist law")
    print("     (slow_speed/rolling stay 0 here because sample wheel speed is 0).")


# ---------------------------------------------------------------------------
# D. 10 x 7 s zero-command sequences (MuJoCo closed loop or synthetic)
# ---------------------------------------------------------------------------

def load_plant():
    try:
        import numpy as np
        sys.path.insert(0, str(ROOT / "04-工具" / "wheel_sim" / "contact"))
        from plant import start as plant_start, mj
        return np, plant_start, mj
    except Exception as exc:  # pragma: no cover - fallback path
        print("  (MuJoCo plant unavailable: %s; using deterministic multi-step sequences)" % exc)
        return None


def plant_sample(d, pi_half=math.pi / 2):
    out = []
    for name in ("LA", "LE", "LW", "RA", "RE", "RW"):
        q = float(d.joint(name).qpos[0])
        out.append(q - (pi_half if name in ("LA", "LE", "RA", "RE") else 0.0))
    for name in ("LA", "LE", "LW", "RA", "RE", "RW"):
        out.append(float(d.joint(name).qvel[0]))
    M = d.xmat[1]
    out.extend([math.asin(max(-1.0, min(1.0, -M[6]))),
                math.atan2(M[7], M[8])])
    out.extend([float(v) for v in d.qvel[3:6]])
    return out


def run_sequence(r30, full, steps, initial_sample, advance=None, synth=None,
                 label=""):
    c30, cf = r30.new_ctl(), full.new_ctl()
    sample = initial_sample
    max_raw = max_sent = 0.0
    fmax = {name: 0.0 for name in COMMON_FIELDS}
    max_near = 0.0
    max_near_f = 0.0
    max_load_mag = max_load = max_path = max_speed = 0.0
    for k in range(steps):
        sarr = to_arr(sample)
        ret30, raw30 = c30.step(sarr, 0.0, 0.0, R30_LEG, 0.0, starting=0)
        retf, rawf = cf.step(sarr, 0.0, 0.0, R30_LEG, 0.0, starting=0)
        if ret30 != 1 or retf != 1:
            raise AssertionError("%s step %d rejected: ret=%d/%d" %
                                 (label, k, ret30, retf))
        max_raw = max(max_raw, max_diff(raw30, rawf))
        c30.assist(sarr)
        cf.assist(sarr)
        clipped30 = apply_wheel_caps(c30.out)
        clippedf = apply_wheel_caps(cf.out)
        ramp = 1.0 if k >= 10 else (k + 1) * 0.1
        c30.sent(ramp, clipped30)
        cf.sent(ramp, clippedf)
        sent30 = [float(c30.out[i]) * ramp for i in range(6)]
        sentf = [float(cf.out[i]) * ramp for i in range(6)]
        max_sent = max(max_sent, max_diff(sent30, sentf))
        for name in COMMON_FIELDS:
            fmax[name] = max(fmax[name], abs(c30.get(name) - cf.get(name)))
        near = c30.get("near_origin")
        max_near = max(max_near, near)
        max_near_f = max(max_near_f, cf.get("near_origin"))
        max_load_mag = max(max_load_mag, abs(c30.get("load_magnitude")))
        max_load = max(max_load, abs(c30.get("load")))
        max_path = max(max_path, abs(c30.get("path")))
        max_speed = max(max_speed, abs(c30.get("speed")))
        if advance is not None:
            sample = advance(sent30, k)
        else:
            sample = synth(k + 1)
    end = {name: abs(c30.get("length", i) - cf.get("length", i))
           for i, name in ((0, "length0"), (1, "length1"))}
    assert cf.get("motion_used") == 0, "zero-command run must not latch motion_used"
    end.update({"tilt0": abs(c30.get("tilt", 0) - cf.get("tilt", 0)),
                "tilt1": abs(c30.get("tilt", 1) - cf.get("tilt", 1)),
                "trim_end": abs(c30.get("trim") - cf.get("trim")),
                "crawl_end": abs(c30.get("crawl") - cf.get("crawl")),
                "near_origin_end": abs(c30.get("near_origin") - cf.get("near_origin")),
                "compensation_end": abs(c30.get("compensation") - cf.get("compensation"))})
    return dict(label=label, max_raw=max_raw, max_sent=max_sent,
                field_max=max(fmax.values()), fields=fmax, max_near=max_near,
                max_near_f=max_near_f, end_diff=end,
                max_load_mag=max_load_mag, max_load=max_load,
                max_path=max_path, max_speed=max_speed,
                trim_end=c30.get("trim"), crawl_end=c30.get("crawl"),
                path_end=c30.get("path"), speed_end=c30.get("speed"))


def synthetic_sample(case_index, k):
    """10 deterministic 7 s sample sequences around the upright stance."""
    t = k * DT
    amp = 0.015 + 0.004 * (case_index % 3)
    period = 1.6 + 0.15 * case_index
    w = 2 * math.pi / period
    theta = amp * math.sin(w * t + 0.4 * case_index)
    pitch = amp * 0.7 * math.sin(1.3 * w * t + 1.1 * case_index)
    roll = amp * 0.5 * math.sin(0.9 * w * t + 0.3 * case_index)
    length = 0.120 + 0.003 * math.sin(0.7 * w * t + 0.2 * case_index)
    hip_amp = 0.25
    hip_vel = [hip_amp * math.cos(w * t + 0.5 * i) for i in range(4)]
    wheel_vel = [1.4 * math.sin(1.1 * w * t + 0.4 * i) for i in range(2)]
    wx = 0.05 * math.sin(1.7 * w * t)
    wy = 0.08 * math.sin(1.2 * w * t + 0.7)
    wz = 0.06 * math.sin(0.8 * w * t + 0.2)
    return make_sample(length, theta, pitch, roll, hip_vel, wheel_vel,
                       (0.0, 0.0), wx, wy, wz)


CLOSED_CASES = [
    ("base", dict(pitch=0.0, theta=0.0, roll=0.0, friction=(0, 0, 0, 0), push=0.0)),
    ("pitch+3", dict(pitch=3.0, theta=0.0, roll=0.0, friction=(0, 0, 0, 0), push=0.0)),
    ("pitch-3", dict(pitch=-3.0, theta=0.0, roll=0.0, friction=(0, 0, 0, 0), push=0.0)),
    ("theta+3", dict(pitch=0.0, theta=3.0, roll=0.0, friction=(0, 0, 0, 0), push=0.0)),
    ("theta-3", dict(pitch=0.0, theta=-3.0, roll=0.0, friction=(0, 0, 0, 0), push=0.0)),
    ("push4N@3.2s", dict(pitch=0.0, theta=0.0, roll=0.0,
                         friction=(0, 0, 0, 0), push=4.0, push_at=(1600, 1650))),
    ("fric0.15", dict(pitch=0.0, theta=0.0, roll=0.0,
                      friction=(0.15, 0.15, 0.15, 0.15), push=0.0)),
    ("fric-mix+pitch+3", dict(pitch=3.0, theta=0.0, roll=0.0,
                              friction=(0.18, 0.10, 0.18, 0.10), push=0.0)),
    ("fric0.15+push@3.2s", dict(pitch=0.0, theta=0.0, roll=0.0,
                                friction=(0.15, 0.15, 0.15, 0.15),
                                push=4.0, push_at=(1600, 1650))),
    ("fric0.15+pitch-3+roll1", dict(pitch=-3.0, theta=0.0, roll=1.0,
                                    friction=(0.15, 0.15, 0.15, 0.15), push=0.0)),
]


def test_sequences(r30, full):
    print(BAR)
    print("D. 10 x 7 s zero-command sequences (explicit leg=0.120 vs R30)")
    print(BAR)
    plant = load_plant()
    results = []
    if plant is not None:
        np, plant_start, mj = plant
        print("Mode: MuJoCo closed loop (direct balance_step, explicit leg=0.120, "
              "R30 stand.c post-chain)")
        for name, cfg in CLOSED_CASES:
            p, d = plant_start(length=0.120, pitch=cfg["pitch"] * DEG,
                               theta=cfg["theta"] * DEG, roll=cfg["roll"] * DEG)
            for axis, resistance in zip(("LA", "LE", "RA", "RE"), cfg["friction"]):
                idx = p.joint(axis).dofadr[0]
                p.dof_frictionloss[idx] = resistance
                p.dof_solref[idx, 0] = 0.002
                p.dof_solimp[idx, :2] = 0.999
            mj.mj_forward(p, d)
            state = {"effort": np.zeros(6),
                     "delay": deque([np.zeros(6), np.zeros(6)])}

            def advance(sent, k, p=p, d=d, cfg=cfg, state=state):
                st = state
                st["delay"].append(np.array(sent, dtype=float))
                st["effort"] += (1.0 - math.exp(-DT / 0.006)) * (
                    st["delay"].popleft() - st["effort"])
                d.ctrl[:] = st["effort"] / p.actuator_gear[:, 0]
                p0, p1 = cfg.get("push_at", (400, 450))
                d.xfrc_applied[1, 0] = cfg["push"] if p0 <= k < p1 else 0.0
                for _ in range(4):
                    mj.mj_step(p, d)
                return plant_sample(d)

            initial = plant_sample(d)
            # 3500 ticks at 2 ms = 7 s. Balance starts zeroed on the first HOLD
            # tick (starting=0), exactly as stand.c after ENABLING.
            res = run_sequence(r30, full, 3500, initial, advance=advance,
                               label=name)
            results.append(res)
            print("  %-24s raw %.2e  sent %.2e  fields %.2e  near %.4f  "
                  "|load|max %.3f  trim %+.2e  path %+.1f mm  speed %+.1f mm/s" %
                  (name, res["max_raw"], res["max_sent"], res["field_max"],
                   res["max_near"], res["max_load_mag"], res["trim_end"],
                   res["path_end"] * 1000, res["speed_end"] * 1000))
    else:
        print("Mode: deterministic multi-step sequences (no MuJoCo)")
        for idx, (name, _cfg) in enumerate(CLOSED_CASES):
            res = run_sequence(r30, full, 3500, synthetic_sample(idx, 0),
                               synth=lambda k, idx=idx: synthetic_sample(idx, k),
                               label=name)
            results.append(res)
            print("  %-24s raw %.2e  sent %.2e  fields %.2e  near %.4f  "
                  "|load|max %.3f  trim %+.2e  crawl %+.2e" %
                  (name, res["max_raw"], res["max_sent"], res["field_max"],
                   res["max_near"], res["max_load_mag"], res["trim_end"],
                   res["crawl_end"]))

    max_raw = max(r["max_raw"] for r in results)
    max_sent = max(r["max_sent"] for r in results)
    max_field = max(r["field_max"] for r in results)
    max_end = max(max(r["end_diff"].values()) for r in results)
    max_near = max(r["max_near"] for r in results)
    print("Summary over 10 x 3500 steps:")
    print("  max raw  |R30-FULL|      : %.3e N m" % max_raw)
    print("  max sent |R30-FULL|      : %.3e N m" % max_sent)
    print("  max internal field diff  : %.3e" % max_field)
    print("  max end field diff       : %.3e" % max_end)
    print("  max near_origin (R30)    : %.6f  (max FULL %.6f)" %
          (max_near, max(r["max_near_f"] for r in results)))
    print("  max |load_magnitude|     : %.6f  (near_origin gate is > 0.022)" %
          max(r["max_load_mag"] for r in results))
    print("  trim at end: " + ", ".join("%+.2e" % r["trim_end"] for r in results))
    assert max_raw < TOL_ZERO, max_raw
    assert max_sent < TOL_ZERO, max_sent
    assert max_field < TOL_FIELD, max_field
    assert max_end < TOL_FIELD, max_end
    assert max_near > 0.01, "FIXED_R30 near_origin never activated"
    print("  -> R30 near_origin/crawl/trim/load/compensation all matched; "
          "near_origin active in closed-loop runs.")
    return results


# ---------------------------------------------------------------------------
# E. 3.0 m/s steady state: x[2] clamp and output caps
# ---------------------------------------------------------------------------

def test_steady_3ms(full):
    print(BAR)
    print("E. 3.0 m/s steady state @150 mm, R5 motion mode: "
          "x[2] = clip(path-iref, 0.40)")
    print(BAR)
    s0 = upright_sample(LEG_CENTER)
    c = full.new_ctl()
    for _ in range(1600):  # 3.2 s: settle -> 1, blend -> 1
        ret, _ = c.step(s0, 0.0, 0.0, LEG_CENTER, 0.0, starting=0)
        assert ret == 1
        assert c.get("motion_used") == 0
    assert abs(c.get("blend") - 1.0) < 1e-6, c.get("blend")
    wheel_v = 3.0 / 0.034 / 2.0  # two hubs, omega*0.034 = 3.0 m/s
    ss = make_sample(LEG_CENTER, 0.0, 0.0, 0.0, wheel_vel=(wheel_v, wheel_v))
    for _ in range(200):  # 0.4 s: speed converges to 3.0 m/s
        ret, _ = c.step(ss, 3.0, 0.0, LEG_CENTER, 0.0, starting=0)
        assert ret == 1
    assert abs(c.get("speed") - 3.0) < 1e-4, c.get("speed")
    assert c.get("motion_used") == 1
    assert c.get("near_origin") == 0
    assert abs(c.get("trim")) < 1e-12
    base = c.clone()
    base_path, base_iref = base.get("path"), base.get("iref")
    leg = leg_solve(ss[0], ss[1])
    l = leg["l"]
    g0 = [poly(GAIN[i], l) for i in range(6)]
    g1 = [poly(GAIN[6 + i], l) for i in range(6)]
    force_base = GRAV_TERM + 850 * (LEG_CENTER - l) - 38 * leg["dl"]

    def expected_motion(x2, speed, pitch=0.0, comp=0.0):
        """Closed-form motion-mode output: clip x[2], no trim/near/2.3x; R5
        fixed_load compensation is added to u[0]."""
        x0 = pitch  # symmetric upright stance: tilt average = pitch
        x1 = 0.0
        x3 = speed - 0.95 * 3.0
        x4 = -pitch
        x5 = 0.0
        u0 = -(g0[0] * x0 + g0[1] * x1 + g0[2] * x2 + g0[3] * x3 +
               g0[4] * x4 + g0[5] * x5)
        u1 = -(g1[0] * x0 + g1[1] * x1 + g1[2] * x2 + g1[3] * x3 +
               g1[4] * x4 + g1[5] * x5)
        u0 += comp
        return [leg["la"] * force_base + leg["ba"] * u1,
                leg["le"] * force_base + leg["be"] * u1,
                u0,
                leg["la"] * force_base + leg["ba"] * u1,
                leg["le"] * force_base + leg["be"] * u1,
                u0]

    print("Steady 3.0 m/s state @150 mm: speed=%.5f m/s, motion_used=%d, "
          "near_origin=%.1f, trim=%.1e, blend=%.4f, iref=%.3f m, path=%.3f m" %
          (base.get("speed"), base.get("motion_used"), base.get("near_origin"),
           base.get("trim"), base.get("blend"), base_iref, base_path))

    runs = {}
    for off in (-1.0, -0.50, -0.30, -0.15, 0.15, 0.30, 0.50, 1.0):
        cc = base.clone()
        cc.set("path", base_iref + off)
        cc.set("trim", 0.0)
        ret, out = cc.step(ss, 3.0, 0.0, LEG_CENTER, 0.0, starting=0)
        assert ret == 1
        err = cc.get("path") - cc.get("iref")
        x2 = max(-0.40, min(0.40, err))
        near = cc.get("near_origin")
        speed = cc.get("speed")
        comp = cc.get("compensation")
        exp = clip_out(expected_motion(x2, speed, comp=comp))
        err_out = max_diff(out, exp)
        assert cc.get("motion_used") == 1
        assert abs(near) < 1e-9
        assert abs(cc.get("trim")) < 1e-12
        assert abs(err - off) < 1e-3, (off, err)
        assert err_out < TOL_DERIVED, (off, err_out, out, exp)
        runs[off] = dict(out=out, err=err, x2=x2, near=near, trim=cc.get("trim"),
                         exp=exp, err_out=err_out, comp=comp,
                         speed=cc.get("speed"), path=cc.get("path"),
                         iref=cc.get("iref"))
        print("  path-iref=%+.3f m -> x[2]=%+.4f m -> outputs %s; "
              "max |FULL - closed-form| = %.2e" %
              (err, x2, " ".join("%+.4f" % v for v in out), err_out))

    # Motion mode uses x[2]=clip(path-iref, 0.40): +-0.30 stays +-0.30, while
    # +-0.50 and +-1.00 both clip to +-0.40 and give identical outputs.
    assert abs(runs[-1.0]["x2"] + 0.40) < 1e-9
    assert abs(runs[-0.50]["x2"] + 0.40) < 1e-9
    assert abs(runs[-0.30]["x2"] + 0.30) < 1e-6
    assert abs(runs[-0.15]["x2"] + 0.15) < 1e-6
    assert abs(runs[1.0]["x2"] - 0.40) < 1e-9
    assert abs(runs[0.50]["x2"] - 0.40) < 1e-9
    assert abs(runs[0.30]["x2"] - 0.30) < 1e-6
    assert abs(runs[0.15]["x2"] - 0.15) < 1e-6
    assert max_diff(runs[-1.0]["out"], runs[-0.50]["out"]) < 1e-6
    assert max_diff(runs[1.0]["out"], runs[0.50]["out"]) < 1e-6
    print("  error -0.50 vs -1.00 -> identical outputs (max diff %.2e N m)" %
          max_diff(runs[-1.0]["out"], runs[-0.50]["out"]))
    print("  error +0.50 vs +1.00 -> identical outputs (max diff %.2e N m)" %
          max_diff(runs[1.0]["out"], runs[0.50]["out"]))
    print("  note: +-0.30 gives x[2]=+-0.30 (not clipped); saturation starts "
          "beyond |path-iref|=0.40.")

    # Output deltas must follow the LQR position row only (all other x and
    # fixed_load compensation identical across these clones).
    for a, b in ((-0.15, -0.30), (-0.30, -0.50), (0.15, 0.30), (0.30, 0.50)):
        dx2 = runs[b]["x2"] - runs[a]["x2"]
        du0 = -g0[2] * dx2
        du1 = -g1[2] * dx2
        predicted_la = leg["ba"] * du1
        predicted_le = leg["be"] * du1
        measured = [runs[b]["out"][i] - runs[a]["out"][i] for i in range(6)]
        expected = [predicted_la, predicted_le, du0, predicted_la, predicted_le, du0]
        err = max_diff(measured, expected)
        print("  x[2] %+.4f -> %+.4f (dx2=%+.4f): measured delta [%s], predicted [%s], "
              "max err %.2e" %
              (runs[a]["x2"], runs[b]["x2"], dx2,
               " ".join("%+.5f" % v for v in measured),
               " ".join("%+.5f" % v for v in expected), err))
        assert err < TOL_DERIVED, err
    for off, r in runs.items():
        assert all(math.isfinite(v) for v in r["out"])
        assert all(abs(r["out"][i]) <= CAPS[i] + 1e-6 for i in range(6)), (off, r["out"])

    # Motion mode clears trim and ignores its stored value.
    ct_ = base.clone()
    ct_.set("path", base_iref + 0.30)
    ct_.set("trim", 0.05)
    rett, out_t = ct_.step(ss, 3.0, 0.0, LEG_CENTER, 0.0, starting=0)
    assert rett == 1
    assert abs(ct_.get("trim")) < 1e-12
    assert ct_.get("motion_used") == 1
    assert max_diff(out_t, runs[0.30]["out"]) < 1e-9
    print("  seeded trim=0.05 in motion mode -> trim=%.1e, output identical to "
          "trim=0 (x[2] uses path-iref only)" % ct_.get("trim"))

    # R5 restores fixed_load compensation in motion mode: the observer runs and
    # the compensation is added to u[0].
    c0_ = base.clone()
    c0_.set("path", base_iref + 0.30)
    c0_.set("trim", 0.0)
    cL_ = base.clone()
    cL_.set("path", base_iref + 0.30)
    cL_.set("trim", 0.0)
    cL_.set("load", 0.10)
    cL_.set("load_magnitude", 0.10)
    r0, o0_ = c0_.step(ss, 3.0, 0.0, LEG_CENTER, 0.0, starting=0)
    rL, oL_ = cL_.step(ss, 3.0, 0.0, LEG_CENTER, 0.0, starting=0)
    assert r0 == 1 and rL == 1
    assert cL_.get("motion_used") == 1 and cL_.get("near_origin") == 0
    assert cL_.get("compensation") > 0.05, cL_.get("compensation")
    comp0, compL = c0_.get("compensation"), cL_.get("compensation")
    dcomp = compL - comp0
    assert abs((oL_[2] - o0_[2]) - dcomp) < 1e-6, (oL_[2] - o0_[2], dcomp)
    assert abs((oL_[5] - o0_[5]) - dcomp) < 1e-6, (oL_[5] - o0_[5], dcomp)
    assert all(abs(oL_[i] - o0_[i]) < 1e-9 for i in (0, 1, 3, 4))
    print("  fixed_load compensation in motion mode: seeded load=0.10 -> "
          "load=%.4f compensation=%.5f; wheel output shift vs load=0 = %+.5f N m "
          "(= dcomp %+.5f)" %
          (cL_.get("load"), compL, oL_[2] - o0_[2], dcomp))

    # Perturbed steady cruise: pitch +5.7 deg pushes the wheel demand above
    # 0.60 N m while x[2] is clipped at +0.40 m (path-iref=+1.00 m).
    pert = list(ss)
    pert[12] = 0.10  # pitch (rad)
    cp = base.clone()
    cp.set("path", base_iref + 1.0)
    cp.set("trim", 0.0)
    retp, outp = cp.step(pert, 3.0, 0.0, LEG_CENTER, 0.0, starting=0)
    assert retp == 1
    err_p = cp.get("path") - cp.get("iref")
    x2_p = max(-0.40, min(0.40, err_p))
    assert abs(x2_p - 0.40) < 1e-7
    assert cp.get("motion_used") == 1
    assert abs(cp.get("near_origin")) < 1e-9
    assert abs(cp.get("trim")) < 1e-12
    comp_p = cp.get("compensation")
    exp_p = clip_out(expected_motion(x2_p, cp.get("speed"), pitch=0.10, comp=comp_p))
    err_p_out = max_diff(outp, exp_p)
    assert err_p_out < TOL_DERIVED, (err_p_out, outp, exp_p)
    assert all(math.isfinite(v) for v in outp)
    assert all(abs(outp[i]) <= CAPS[i] + 1e-6 for i in range(6)), outp
    assert abs(outp[2] - 0.60) < 1e-5 and abs(outp[5] - 0.60) < 1e-5, outp
    print("Perturbed steady state @150 mm (pitch=+5.7 deg, path-iref=+1.00 m, "
          "speed=3.0 m/s):")
    print("  x[2]=%+.4f m; outputs [%s]; max |FULL - closed-form| = %.2e N m" %
          (x2_p, " ".join("%+.4f" % v for v in outp), err_p_out))
    print("  -> wheel outputs still capped at +0.60 N m; joints within 2.0 N m.")
    print("  -> R5 motion mode: x[2]=clip(path-iref, 0.40), no 2.3x/near_origin/trim;")
    print("     fixed_load compensation applied (comp=%+.5f), saturates at |err|>0.40." %
          comp_p)


# ---------------------------------------------------------------------------
# main
# ---------------------------------------------------------------------------

def main():
    t0 = time.time()
    TMP_ROOT.mkdir(parents=True, exist_ok=True)
    # Do not use tempfile.mkdtemp() here: on this Windows sandbox its 0700
    # directory creation produces a child directory the confined process
    # cannot create files in. A plain mkdir keeps the normal inherited ACL.
    stamp = time.strftime("%Y%m%d_%H%M%S")
    for attempt in range(100):
        folder = TMP_ROOT / ("verify_full_control_%s_%d_%d" %
                             (stamp, os.getpid(), attempt))
        try:
            folder.mkdir()
            break
        except FileExistsError:
            continue
    else:
        raise SystemExit("could not create a temp directory under 99-临时文件")
    gcc = find_gcc()
    libs = []
    ok = False
    try:
        print("gcc:", gcc)
        paths = {}
        for kind in ("r30", "full", "off"):
            paths[kind] = build_variant(folder / kind, kind, gcc)
        r30 = Lib(paths["r30"], full=False, tag="r30")
        full = Lib(paths["full"], full=True, tag="full")
        off = Lib(paths["off"], full=False, tag="off")
        libs = [r30, full, off]
        print("Built R30, FULL_DEMO and no-FULL_DEMO controller DLLs in:")
        print(" ", folder)
        print("R30 defines:", " ".join(d[2:] for d in R30_DEFS))
        print()

        test_zero_random(r30, full, off)
        print()
        test_null_default(r30, full)
        print()
        test_motion_commands(r30, full)
        print()
        test_stationkeeping(r30, full)
        print()
        test_sequences(r30, full)
        print()
        test_steady_3ms(full)
        print()
        print(BAR)
        print("ALL CHECKS PASSED in %.1f s" % (time.time() - t0))
        print(BAR)
        ok = True
    finally:
        for lib in libs:
            free_lib(lib)
        libs.clear()
        if ok:
            try:
                shutil.rmtree(folder)
                if folder.exists():
                    print("NOTE: temp dir still present (DLL lock?):", folder)
                else:
                    print("Temp build directory removed:", folder)
            except OSError as exc:
                print("NOTE: could not remove temp dir %s: %s" % (folder, exc))
        else:
            print("Build/test failed; temp files kept for inspection:", folder)


if __name__ == "__main__":
    main()
