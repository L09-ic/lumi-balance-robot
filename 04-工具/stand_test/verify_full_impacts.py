"""R17 closed-loop impact, ledge and counter-stick regressions. Run in wheel_sim/.venv."""
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import sys
import tempfile

import numpy as np
import verify_full_terrain as sim


def trial(case):
    kind, size, raw, drag = case
    name = f"{kind} {size} CH2={raw} drag={drag}"
    events = {1700: (raw, 992, 992), 4400: sim.idle}
    seconds, step = 14, size
    wall_x = 2.0 if kind == "runup" else .9
    if kind == "reverse":
        events = {1700: sim.forward, 6500: sim.idle, 6500+size: sim.reverse}
        seconds, step = 21, 0
    elif kind == "runup":
        events[4900] = sim.idle
    elif kind == "wall":
        events[3900] = sim.idle
    elif kind == "escape":
        events = {1700: (raw, 992, 992), 3700: (835, 992, 992), 5100: sim.idle}

    host = sim.host
    with tempfile.TemporaryDirectory(dir=host.ROOT / "99-临时文件") as tmp:
        work = Path(tmp)
        ctx = host.Context(work, host.build_full(work), None, None, None, None)
        try:
            r = sim.simulate(ctx.fresh_full(), name, events, seconds, step_mm=step,
                             kind="wall" if kind in ("escape", "runup") else kind,
                             wall_x=wall_x, drag=drag,
                             filtered=True, measure=True)
        except AssertionError as exc:
            return False, f"{name} {exc}"
        finally:
            ctx.unload()
    margin = r[:, 5].min()
    tilt = abs(r[:, 3:5]).max()
    peak = r[:, 27].max()
    hits = int(r[-1, 24])
    bridged = int(r[-1, 26])
    summary = (f"{name} tilt={tilt:.2f} margin={margin:.2f} peak={peak:.2f} "
               f"hits={hits} gyro={bridged} x={r[-1,12]:.2f}")
    entry = 0.
    if hits:
        first = np.flatnonzero(r[:, 24])[0]
        entry = r[max(0, first-4), 23]
        summary += f" entry={entry:.3f}"
    if kind == "up":
        summary += f" yaw={abs(r[:, 22]).max():.3f}"
        summary += " cleared" if r[-1, 12] > 1.5 else " at-edge"
    ok = margin > 0 and tilt < 12 and not r[:2500, 24].any()
    if kind == "reverse":
        tail = r[6500+size:]
        cmd = np.flatnonzero(tail[:, 1] < -.001)
        vel = np.flatnonzero(tail[:, 23] < -.10)
        ok &= (hits == 0 and len(cmd)>0 and cmd[0] <= 110 and len(vel)>0 and vel[0] <= 420
               and r[-1, 23] < -1.)
        cmd_ms = cmd[0]*2 if len(cmd) else None
        vel_ms = vel[0]*2 if len(vel) else None
        return ok, f"{summary} cmd_ms={cmd_ms} body_ms={vel_ms}"
    ok &= r[-1, 9] == 0 and np.ptp(r[-250:, 12]) < .008
    if kind == "down":
        ok &= bridged > 0 and r[-1, 12] > 1.5
    elif kind == "up":
        ok &= hits == 1 and peak > .7
        # A held drive must actually clear the step, without turning sideways.
        if raw >= 1150:
            ok &= r[-1, 12] > 1.5 and abs(r[:, 22]).max() < .50
        else:
            # At a crawl the wheels can stay at the edge. Require a stable
            # stop and no repeated drive attempts while CH2 is held.
            ok &= r[:, 12].max() > .84 and (r[:, 25].any() or r[-1, 12] > 1.5)
    elif kind == "escape":
        ok &= (r[3699, 25] and not r[3700, 25] and r[3710, 1] < 0
               and r[-1, 12] < .5 and r[:, 12].max() < .90)
    else:
        if kind == "runup":
            # Demand actual contact and verify the nominal 0.802 m/s approach.
            ok &= hits == 1
            if raw == 1255:
                ok &= .78 < entry < .83
        ok &= wall_x-.15 < r[:, 12].max() < wall_x and not r[-1, 25]
    return ok, summary


if __name__ == "__main__":
    cases = [(kind, h, raw, d) for kind in ("up", "down") for h in (20, 30)
             for raw in (1150, 1255, 1450) for d in (0, 1)]
    cases += [("wall", h, raw, d) for h in (100, 300) for raw in (1110, 1120, 1150)
              for d in (0, 1)]
    cases += [("escape", 100, 1150, d) for d in (0, 1)]
    cases += [("reverse", n, 172, d) for n in (1200, 1400, 1650, 1850, 2050)
              for d in (0, 1)]
    if "--boundary" in sys.argv:
        # Separate stress sweep. Keep failures visible and return nonzero.
        cases = [(kind, h, raw, d) for kind, h in
                 (("up", 20), ("up", 30), ("wall", 100), ("wall", 300))
                 for raw in (1175, 1200, 1225) for d in (0, 1)]
        cases += [("wall", 100, 1255, d) for d in (0, 1)]
    if "--nearby" in sys.argv:
        # Probe neighboring stick values and an intermediate ledge height.
        cases = [(kind, h, raw, d) for kind, h in
                 (("up", 20), ("up", 25), ("up", 30), ("wall", 100))
                 for raw in (1140, 1160, 1170, 1180, 1190, 1210) for d in (0, 1)]
    if "--runup" in sys.argv:
        # Known stress limit. Keep a longer approach separate from the 0.9 m baseline.
        cases = [("runup", 100, raw, d) for raw in (1175, 1200, 1225, 1255)
                 for d in (0, 1)]
    if "--stairs" in sys.argv:
        # Small changes in approach phase can cause one wheel to stick.
        cases = [("up", 30, raw, d) for raw in range(1150, 1196) for d in (0, 1)]
    if "--faster" in sys.argv:
        # Revisit speeds reached during the R16 cruise overshoot.
        cases = [("runup", 100, raw, d) for raw in (1260, 1265, 1270) for d in (0, 1)]
    failed = []
    with ProcessPoolExecutor(max_workers=5) as pool:
        for ok, msg in pool.map(trial, cases):
            print("OK" if ok else "FAIL", msg, flush=True)
            if not ok:
                failed.append(msg)
    assert not failed, failed
    print(f"PASS {len(cases)} impact and reversal cases")
