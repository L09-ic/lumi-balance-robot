"""Run with wheel_sim/.venv. Use the firmware IMU filter during turns and stops."""
import tempfile
from pathlib import Path

import numpy as np
import verify_full_terrain as sim


def run(ctx, raw, turn=0, drag=False, long_drive=False):
    start = 6500 if raw in (1811, 172) else 4200
    if long_drive:
        start = 1700 + 30*500
    cruise = (raw, 992, 992)
    events = {1700: cruise}
    release = start
    if turn:
        events[start] = (raw, 992, 172 if turn > 0 else 1811)
        events[start + 1600] = cruise
        release += 2100
    events[release] = sim.idle
    name = f"CH2={raw} turn={turn:+d} drag={int(drag)} hold={(start-1700)/500:g}s"
    r = sim.simulate(ctx.fresh_full(), name, events, int(release/500 + 10),
                     drag=drag, filtered=True, measure=True)
    # Columns from simulate(): physical pose, firmware estimates, tire contact.
    pitch_err, roll_err = abs(r[:, 20:22] - r[:, 3:5]).max(axis=0)
    low_ms = r[:, 15].sum()
    if turn:
        steady = r[start+650:start+1500]
        yaw = steady[:, 14].mean() * turn
        speed = steady[:, 2].mean()
        print(f"{name} v={speed:.3f} yaw={yaw:.3f} low={low_ms:.1f}ms "
              f"roll_err={roll_err:.3f} pitch_err={pitch_err:.3f}", flush=True)
        assert abs(speed - max(0, raw-1052)*3/759) < .10, name
        assert yaw > .60 and abs(yaw - turn*steady[:, 13].mean()) < .06, name
        assert low_ms < 10, name
    else:
        # Use body travel, independent of wheel spin and the parking reference.
        x = r[release:, 12] * (1 if raw > 992 else -1)
        peak = x.argmax()
        # Count every backward excursion, even if the body later advances.
        rollback = (np.maximum.accumulate(x) - x).max()
        print(f"{name} brake={x[peak]-x[0]:.3f}m rollback={rollback*1000:.1f}mm "
              f"pitch_err={pitch_err:.3f}", flush=True)
        assert abs(r[release-1, 2]) > .3 and x[peak] > x[0], name
        if raw in (1811, 172):
            assert 2.9 < abs(r[release-1, 2]) < 3.2, name
            assert x[peak] - x[0] < 4.25, name
            assert low_ms == 0 and r[release:, 5].min() > 2, name
        assert rollback < .020, name
        assert np.ptp(x[-250:]) < .006, name
    assert r[:, 5].min() > 0 and abs(r[:, 3:5]).max() < 12, name
    assert max(pitch_err, roll_err) < .6, name
    assert r[-1, 9] == 0 and np.mean(abs(r[-250:, 2])) < .035, name


if __name__ == "__main__":
    host = sim.host
    cases = [(raw, direction, False) for raw in (1811, 1650, 1450, 1255, 992)
             for direction in (1, -1)]
    cases += [(1811, direction, True) for direction in (1, -1)]
    cases += [(raw, 0, drag) for raw in (1150, 1255, 1450, 1811, 172)
              for drag in (False, True)]
    cases += [(raw, 0, True, True) for raw in (1450, 1811)]
    with tempfile.TemporaryDirectory(dir=host.ROOT / "99-临时文件") as tmp:
        work = Path(tmp)
        ctx = host.Context(work, host.build_full(work), None, None, None, None)
        failed = []
        try:
            for case in cases:
                try:
                    run(ctx, *case)
                except AssertionError as exc:
                    failed.append(case)
                    print("FAIL", case, exc, flush=True)
        finally:
            ctx.unload()
        assert not failed, failed
        print(f"PASS {len(cases)} filtered turn and stopping cases")
