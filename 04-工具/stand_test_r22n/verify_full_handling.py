"""R20 closed-loop CH2 repeatability, height-dependent launch and steering."""
import argparse
import csv
import tempfile
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
import verify_full_terrain as sim


def trial(task):
    dll, height, raw, noise, drag, turn = task
    start, release = 2400, 9600
    events = {start: (raw, 992, 992), release: sim.idle}
    if height != 150:
        events[1650] = sim.up if height > 150 else sim.down
        events[1650 + round(abs(height - 150) / .14)] = sim.idle
    if noise:
        # 14 ms between RC updates. Mix two hand motions with seeded noise.
        rng = np.random.default_rng(120)
        for k in range(start + 1000, release, 7):
            delta = round(noise * (.60*np.sin(.008*k) + .25*np.sin(.04*k)
                                   + .15*rng.uniform(-1, 1)))
            events[k] = (raw + delta, 992, 992)
    if turn:
        events[release-2000] = (raw, 992, turn)

    host = sim.host
    with tempfile.TemporaryDirectory(dir=host.ROOT / "99-临时文件") as tmp:
        ctx = host.Context(Path(tmp), dll, None, None, None, None)
        try:
            r = sim.simulate(ctx.fresh_full(), str(task[1:]), events, 28,
                             drag=drag, filtered=True, measure=True)
        finally:
            ctx.unload()

    # Resolve body travel along the instantaneous heading, independent of
    # wheel odometry. Leave 2 s after a steering change before sampling.
    yaw = r[:-1, 22]
    speed = 500*(np.diff(r[:, 12])*np.cos(yaw) + np.diff(r[:, 18])*np.sin(yaw))
    window = slice(release-(1000 if turn else 2000), release)
    ref = sim.host.expect_target_speed(raw)
    if height in (120, 185):
        ref = np.clip(ref, -1.2, 1.2)
    cmd = r[window, 1]
    body = speed[window]
    direction = np.sign(ref)
    rise = (np.diff(r[start-1:release, 1])*direction*500).max()
    yaw_rate = r[window, 14].mean()
    ok = (np.min(r[:, 5]) > 0 and np.max(abs(r[:, 3:5])) < 12
          and abs(body.mean()-ref) < .04 and np.ptp(body) < .04
          and r[-1, 9] == 0 and np.ptp(r[-250:, 12]) < .008)
    if turn:
        ok &= abs(yaw_rate - r[window, 13].mean()) < .06 and r[:, 15].sum() < 10
    return dict(height_mm=height, ch2=raw, jitter=noise, drag=drag, ch4=turn or 992,
                ref_mps=round(ref, 4), body_mps=round(body.mean(), 4),
                cmd_span=round(np.ptp(cmd), 5), body_span=round(np.ptp(body), 5),
                overshoot=round((speed[start:release]*direction).max()-abs(ref), 4),
                cmd_accel=round(rise, 4), yaw_rad_s=round(yaw_rate, 4),
                hip_margin_deg=round(r[:, 5].min(), 2), low_ms=r[:, 15].sum(),
                passed=int(ok))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--csv", type=Path)
    parser.add_argument("--baseline", type=Path, help="R19 User directory for comparison only")
    args = parser.parse_args()
    cases = [(150, raw, jitter, d, 0) for raw in (1110, 1150, 1255, 1450, 1650, 1780, 729, 534)
             for jitter in (0, 12) for d in (0, 1)]
    cases += [(h, raw, 0, 0, 0) for h in (120, 130, 150, 175, 185) for raw in (1811, 172)]
    cases += [(150, raw, 0, 0, turn) for raw in (992, 1178, 1305, 1432, 1811)
              for turn in (172, 1811)]
    host = sim.host
    if args.baseline:
        host.FULL_USER = args.baseline.resolve()
    with tempfile.TemporaryDirectory(dir=host.ROOT / "99-临时文件") as tmp:
        dll = host.build_full(Path(tmp))
        with ProcessPoolExecutor(max_workers=8) as pool:
            rows = list(pool.map(trial, [(dll, *case) for case in cases]))
    if args.csv:
        with args.csv.open("w", newline="", encoding="utf-8-sig") as out:
            writer = csv.DictWriter(out, fieldnames=rows[0])
            writer.writeheader()
            writer.writerows(rows)
    for row in rows:
        if not row["passed"]:
            print("FAIL", row)
    print(f"{sum(row['passed'] for row in rows)}/{len(rows)} handling cases")
    if not args.baseline:
        assert all(row["passed"] for row in rows)
        for row in rows:
            if row["jitter"]:
                assert row["cmd_span"] < .001, row
            if row["height_mm"] in (120, 185):
                assert .20 <= row["cmd_accel"] <= .212, row
            if row["ch2"] == 992:
                assert abs(row["yaw_rad_s"]) > 1.25, row


if __name__ == "__main__":
    main()
