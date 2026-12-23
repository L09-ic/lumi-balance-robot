"""Desktop-only regression with the workspace MuJoCo contact plant. No serial I/O."""
import ctypes as ct
from collections import deque
from pathlib import Path
import math
import os
import shutil
import subprocess
import sys
import tempfile

import numpy as np

HERE = Path(__file__).resolve().parent
USER = HERE.parents[1] / "03-固件工程" / "Stand_Balance" / "User"
sys.path.insert(0, str(HERE.parent / "wheel_sim" / "contact"))
from plant import start, mj, DT, StopMonitor
from control import Control

MONITOR, READY, ENABLING, HOLD, TRIPPED = range(5)
F = ct.c_float
Vec = F * 6
Sample = F * 17
DEG = math.pi / 180


def build(folder, *, fixed=False, replay_r9=False, replay_r10=False, replay_r11=False, revision=None):
    extra=[]
    if revision is not None:
        assert fixed and revision in (22,25,26,27,28,29,30,31,32,33,34,35,36,37,38,39,40,41,42)
        extra=["-DFIXED_R"+str(r) for r in (17,19,20,21,22)]
        if revision==25: extra+=["-DFIXED_R24","-DFIXED_R25"]
        if revision in (28,29,30,31,32,33,34,35,36,37,38,39,40,41,42): extra+=["-DFIXED_R27","-DFIXED_R28"]
        if revision in (29,30,31,32,33,34,35,36,37,38,39,40,41,42): extra.append("-DFIXED_R29")
        if revision in (30,31,32,33,34,35,36,37,38,39,40,41,42): extra.append("-DFIXED_R30")
        if revision in (31,32,33,34,35,36,37,38,39,40,41,42): extra.append("-DFIXED_R31")
        if revision in (32,33,34,35,36,37,38,39,40,41,42): extra.append("-DFIXED_R32")
        if revision in (33,34,35,36,37,38,39,40,41,42): extra.append("-DFIXED_R33")
        if revision==34: extra.append("-DFIXED_R34")
        if revision in (35,36,37,38,39,40,41,42): extra.append("-DFIXED_R35")
        if revision in (36,37,38,39,40,41,42): extra.append("-DFIXED_R36")
        if revision in (37,38,39,40,41,42): extra.append("-DFIXED_R37")
        if revision in (38,39,40,41,42): extra.append("-DFIXED_R38")
        if revision in (39,40,41,42): extra.append("-DFIXED_R39")
        if revision in (40,41,42): extra.append("-DFIXED_R40")
        if revision in (41,42): extra.append("-DFIXED_R41")
        if revision==42: extra.append("-DFIXED_R42")
        if revision in (26,27): extra.append("-DFIXED_R"+str(revision))
    gcc = os.environ.get("CC") or shutil.which("gcc") or r"E:\app\dev c++\Dev-Cpp\MinGW64\bin\gcc.exe"
    env = os.environ.copy()
    env.update(TMP=folder, TEMP=folder, TMPDIR=folder)
    env["PATH"] = str(Path(gcc).parent) + os.pathsep + env["PATH"]
    # ASCII-only arguments also work on older Windows MinGW releases.
    for f in (*USER.glob("*.[ch]"), *HERE.glob("*.[ch]")):
        shutil.copy(f, folder)
    if fixed:
        for f in (USER.parents[1]/"Fixed_Balance"/"User").glob("*.[ch]"):
            shutil.copy(f,folder)
    demo = USER.parents[1] / "battery-ws2812-demo"
    for f in ("Bsp/ws2812.c", "Bsp/ws2812.h", "Core/Inc/demo_config.h"):
        shutil.copy(demo / f, folder)
    subprocess.run([gcc, "-std=c99", "-Wall", "-Wextra", "-Werror", "-O2", "-shared",
                    *(["-DFIXED_HOST","-DFIXED_DIRECT","-DFIXED_FAST","-DFIXED_NO_RUN_ENVELOPE"] if fixed else []), *(["-DREPLAY_R9"] if replay_r9 else []),
                    *(["-DREPLAY_R10"] if replay_r10 else []),
                    *(["-DREPLAY_R11"] if replay_r11 else []), *extra, "-I.", "balance.c", "replay.c", "-o", "test.dll", "-lm"],
                   cwd=folder, check=True, env=env)
    subprocess.run([gcc, "-std=c99", "-Wall", "-Wextra", "-Werror", "-O2", "-I.",
                    *(["-DFIXED_DIRECT","-DFIXED_FAST","-DFIXED_NO_RUN_ENVELOPE"] if fixed else []), *extra, "imu_mock.c", "-o", "imu_mock.exe", "-lm"], cwd=folder, check=True, env=env)
    subprocess.run([str(Path(folder)/"imu_mock.exe")], cwd=folder, check=True, env=env, timeout=10)


def sample(d):
    out = Sample()
    for i, name in enumerate(("LA", "LE", "LW", "RA", "RE", "RW")):
        j = d.joint(name)
        out[i] = j.qpos[0] - (math.pi / 2 if i % 3 != 2 else 0)
        out[i+6] = j.qvel[0]
    M = d.xmat[1]
    out[12:] = [math.asin(-M[6]), math.atan2(M[7], M[8]), *d.qvel[3:6]]
    return out


def match(lib, wheel_cap=.6, lqr_scale=1.0):
    rng = np.random.default_rng(551)
    worst = 0.
    for _ in range(40):
        l = rng.uniform(.115, .125)
        p, d = start(length=l, pitch=rng.uniform(-.045,.045),
                     theta=rng.uniform(-.05,.05), roll=rng.uniform(-.02,.02))
        d.qvel[:] = rng.uniform(-.12,.12,len(d.qvel))
        d.qvel[5] = 0
        ctrl = Control(p)
        ctrl.lqr_scale = lqr_scale
        ref = ctrl.step(d,(.12,0,0,0))
        cap = np.array([2,2,wheel_cap]*2)
        out = Vec()
        assert lib.balance_step(ct.create_string_buffer(lib.balance_bytes()), sample(d), out, 1)
        worst = max(worst, max(abs(np.clip(ref,-cap,cap)-out)))
    assert worst < 1e-5, worst
    print("40 C/Python comparisons, max torque error", worst)


def trial(lib, case, pitch=0., theta=0., push=0.):
    p,d = start(pitch=pitch*DEG,theta=theta*DEG)
    s = sample(d)
    out = Vec()
    lib.status_text.restype = ct.c_char_p

    def tick(sw=1800, cmd=0, fault=0):
        return lib.run_tick(s,out,sw,cmd,fault)

    # No serial input at any point through HOLD. Power-up high is inert.
    def hold(ticks, sw, expected, fault=0):
        for _ in range(ticks):
            assert tick(sw, fault=fault)==expected, (case,lib.status_text())

    def check_lights(tip, body):
        assert [lib.led_pixel(i) for i in range(30)]==[tip]*3+[body]*24+[tip]*3

    hold(320,1800,MONITOR)
    check_lights(0xffffff,0x0000ff)
    # Verify both halves of each flash. CH5 continues cycling in the mock.
    for fault, tip, color in ((2,0,0x0000ff),(1,0xffffff,0xff5000)):
        hold(20,1800,MONITOR,fault)
        observed=set()
        for _ in range(30):
            hold(10,1800,MONITOR,fault)
            assert lib.led_pixel(0)==tip
            observed.add(lib.led_pixel(15))
        assert observed=={0,color}
    for fault, colors in ((13, [0xff,0xc000ff,0xff00,0xff00,0xff00,0xff0000]),
                          (14, [0xff]*6)):
        hold(200,172,MONITOR,fault)
        for _ in range(30):
            hold(10,172,MONITOR,fault)
            for j, color in enumerate(colors):
                assert lib.led_pixel(4+4*j)==lib.led_pixel(5+4*j)==color
            assert lib.led_pixel(0)==lib.led_pixel(29)==0xff
    hold(80,992,MONITOR)
    check_lights(0xc000ff,0x0000ff)
    hold(249,172,MONITOR)
    hold(120,1800,MONITOR)  # short low must not arm
    for fault in (6,7):
        hold(300,172,MONITOR,fault)  # bad mode / no CAN timeout
        assert all(lib.led_pixel(4+4*i)==(0xffff00 if fault==6 else 0xffffff)
                   for i in range(6))
        assert lib.led_pixel(3)==0xff5000 and lib.led_pixel(0)==0xff
    s[0] *= -1
    hold(320,172,MONITOR)  # reversed hip
    check_lights(0x0000ff,0xc000ff)
    s[0] *= -1
    hold(300,1800,MONITOR)  # recovering in high must not arm
    hold(249,172,MONITOR)
    assert tick(172)==READY
    hold(20,172,READY)
    check_lights(0x0000ff,0x00ffff)
    hold(99,1800,READY)
    check_lights(0xffffff,0xffff00)
    assert tick(fault=2)==MONITOR  # link interruption cancels pending start
    hold(200,1800,MONITOR)
    hold(249,172,MONITOR)
    assert tick(172)==READY
    if case=="flat":
        hold(5100,172,READY)  # no blind timeout while low
    hold(99,1800,READY)
    assert tick(172)==READY  # cancel a short high pulse
    hold(99,1800,READY)
    assert tick()==ENABLING
    if case=="ack":
        for _ in range(3):
            st = tick(fault=8)
        assert st==TRIPPED
        return
    assert tick()==HOLD
    if isinstance(case,int):
        if case==9:
            s[12] = 18*DEG
        if case==10:
            s[0] = 83*DEG
        for _ in range(5):
            st = tick(172 if case==11 else 1800,2 if case==12 else 0,case)
        assert st==TRIPPED and not any(out)
        hold(300,172,TRIPPED)
        hold(120,1800,TRIPPED)
        assert lib.led_pixel(15) in (0xff0000,0)
        assert lib.led_pixel(0)==0xffffff
        if case==5:
            for code in range(1,9):
                lib.show_imu_code(code)
                body = [lib.led_pixel(i) for i in range(3,27)]
                assert body.count(0xffffff)==code and body.count(0xff0000)==24-code
                assert body[0]==body[-1]==0xff0000
            for code in (6,7,8):
                lib.show_calibration(code,0)
                body = [lib.led_pixel(i) for i in range(3,27)]
                assert body.count(0xffffff)==code and body.count(0x8000c0)==24-code
            for n in (0,250,500):
                lib.show_calibration(0,n)
                body = [lib.led_pixel(i) for i in range(3,27)]
                assert body.count(0xffffff)==24*n//500 and body==body[::-1]
                assert lib.led_pixel(0)==lib.led_pixel(29)==0xff
        return

    effort = np.zeros(6)
    delay = deque([effort.copy() for _ in range(2)])
    stops = StopMonitor(p)
    peak = np.zeros(6)
    for k in range(2500):
        if k:
            s = sample(d)
            assert tick()==HOLD, (case,k,lib.status_text(),list(s))
        delay.append(np.array(out))
        effort += (1-math.exp(-DT/.006))*(delay.popleft()-effort)
        d.ctrl[:] = effort / p.actuator_gear[:,0]
        peak = np.maximum(peak,abs(effort))
        d.xfrc_applied[1,0] = push if 400<=k<450 else 0.
        for _ in range(4):
            mj.mj_step(p,d)
            stops.sample(d)
    ctrl = Control(p)
    check_lights(0xffffff,0x00ff00)
    ctrl.step(d,(.12,0,0,0))
    th,ph,roll,_,l,r = ctrl.stats[:6]
    err = max(abs(th),abs(ph),abs(roll))/DEG
    mm = max(abs(l-.12), abs(r-.12))*1000
    print(f"{case} end angle {err:.3f} deg, length error {mm:.3f} mm, x={d.qpos[0]*1000:.2f} mm, "
          f"peak hip/wheel {max(peak):.3f}/{max(peak[2::3]):.3f} Nm")
    assert err<.5 and mm<2 and abs(d.qvel[0])<.02 and abs(d.qpos[0])<.025 and not stops.hits


def hub_trial(lib,case):
    _,d=start()
    s=sample(d)
    out=Vec()
    lib.status_text.restype=ct.c_char_p

    def run(n,sw,expected):
        for _ in range(n):
            st=lib.run_tick(s,out,sw,0,case)
            if expected is not None:
                assert st==expected,(case,lib.status_text())
            if st!=HOLD:
                assert not any(out)
        return st

    # 6620 hubs respond to registers only. Upper switch at boot is inert.
    if case==25:
        s[0]*=-1
    run(400,1800,MONITOR)
    if case in (16,17,18,19,20,25):
        run(400,172,MONITOR)
        run(250,1800,MONITOR)
        if case==18:
            assert lib.led_pixel(3)==0xff5000 and lib.led_pixel(12)==0xffffff
        if case==17:
            assert lib.led_pixel(24)==0xc000ff
        assert lib.enabled_hubs()==lib.enabled_hips()==0
        return
    run(249,172,MONITOR)
    run(20,172,READY)
    assert [lib.led_pixel(4+4*i) for i in range(6)]==[0xffff,0xffff,0xff]*2
    run(99,1800,READY)
    assert lib.enabled_hubs()==lib.enabled_hips()==0
    run(1,1800,ENABLING)
    assert lib.enabled_hubs()==2 and lib.enabled_hips()==0
    if case==21:
        assert run(3,1800,None)==TRIPPED and lib.status_text()==b"NO_HUB_ACK"
    elif case==23:
        s[8]=1.0  # actual wheel speed above starting limit
        run(1,1800,TRIPPED)
        assert lib.status_text()==b"START_POSE"
    elif case==24:
        run(1,172,TRIPPED)
    else:
        run(1,1800,ENABLING)
        assert lib.enabled_hubs()==4 and lib.enabled_hips()==4
        if case==22:
            assert run(3,1800,None)==TRIPPED and lib.status_text()==b"NO_ACK"
        else:
            run(25,1800,HOLD)
            run(1,172,TRIPPED)
        return
    assert lib.enabled_hips()==0
    run(100,1800,TRIPPED)


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as folder:
        build(folder)
        cases = [("flat",), ("pitch+",3), ("pitch-",-3), ("leg",0,3), ("push",0,0,4),
                 ("ack",), *((i,) for i in (1,2,3,4,5,9,10,11,12))]
        cases += [(k,) for k in range(15,26)]
        for idx,args in enumerate(cases):
            path = Path(folder)/f"case{idx}.dll"
            shutil.copy(Path(folder)/"test.dll",path)
            lib = ct.CDLL(str(path))
            try:
                if idx==0:
                    match(lib)
                if isinstance(args[0],int) and args[0]>=15:
                    hub_trial(lib,args[0])
                else:
                    trial(lib,*args)
            finally:
                if os.name=="nt":
                    import _ctypes
                    _ctypes.FreeLibrary(lib._handle)
        print("PASS: 5 closed loops + 10 trips + 11 hub handshake cases, CH6 only, dual strip colors and PWM buffers")
