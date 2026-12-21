"""R14 release from cruise, including curved trajectories. Run with wheel_sim/.venv."""
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import tempfile

import numpy as np
import verify_full_terrain as sim


def trial(case):
    height, drag, mu, turn, *early = case
    release = early[0] if early else (7500 if turn else 6500)
    events = {1700: sim.forward, release: sim.idle}
    if height != 150:
        events[800] = sim.up if height > 150 else sim.down
        events[800 + int(abs(height - 150) / .14)] = sim.idle
    if turn:
        events[6500] = (1811, 992, 172 if turn > 0 else 1811)
    host = sim.host
    with tempfile.TemporaryDirectory(dir=host.ROOT / "99-临时文件") as tmp:
        work = Path(tmp)
        ctx = host.Context(work, host.build_full(work), None, None, None, None)
        try:
            r = sim.simulate(ctx.fresh_full(), str(case), events, release//500 + 11,
                             mu=mu, drag=drag, filtered=True, measure=True)
        finally:
            ctx.unload()

    # Project each step of actual body travel on its current horizontal
    # heading. The odometer can include wheel slip and the track can curve.
    stop = r[release-1:]
    heading = stop[:-1, 22]
    ds = (np.diff(stop[:, 12]) * np.cos(heading)
          + np.diff(stop[:, 18]) * np.sin(heading))
    travel = np.r_[0., ds.cumsum()]
    distance = travel.max()
    back = (np.maximum.accumulate(travel) - travel).max()
    speed = np.mean(ds[:10]) / .002
    margin = stop[:, 5].min()
    low_ms = stop[:, 15].sum()
    tilt = abs(stop[:, 3:5]).max()
    summary = (f"h={height} drag={drag} mu={mu} turn={turn:+d} tick={release} v0={speed:.2f} "
               f"distance={distance:.3f} rollback={back*1000:.1f}mm "
               f"margin={margin:.2f} tilt={tilt:.2f} low={low_ms}ms")
    passed = (abs(stop[0, 10]-height) < .2 and (.9 if early else 2.9) < speed < 3.2
              and (not turn or stop[0, 14]*turn > .55)
              and distance < (4.5 if height == 150 else 7.0)
              and back < .020 and low_ms < 10 and margin > 1.5 and tilt < 12
              and stop[-1, 9] == 0 and np.ptp(travel[-250:]) < .006
              and np.max(np.diff(stop[:, 1])) <= 0 and stop[-1, 1] == 0)
    return passed, summary


if __name__ == "__main__":
    cases = [(height, drag, .7, 0) for height in (130, 135, 140, 145, 155, 160, 165, 170, 175)
             for drag in (0, 1)]
    cases += [(150, drag, .35, turn) for turn in (0, 1, -1) for drag in (0, 1)]
    # Full throttle released during acceleration, before steady cruise.
    cases += [(150, drag, .7, 0, tick) for tick in
              (3100, 3300, 3400, 3500, 3800, 4000, 4200, 4500, 5000, 5400, 5800, 6000)
              for drag in (0, 1)]
    failed = []
    with ProcessPoolExecutor(max_workers=4) as pool:
        for ok, summary in pool.map(trial, cases):
            print("OK" if ok else "FAIL", summary, flush=True)
            if not ok:
                failed.append(summary)
    assert not failed, failed
    print(f"PASS {len(cases)} braking cases")
