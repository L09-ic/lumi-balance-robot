"""Single-ledge trials. Default straight regression, --oblique adds stress cases."""
import argparse
import csv
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import tempfile

import numpy as np
import verify_full_terrain as sim


def trial(task):
    dll, h, angle, speed, drag = task
    edge = (4.9 if h in (140, 160) else 5.5) * speed
    raw = 1052 + round(253 * speed)
    release, seconds = 7700, 24
    events = {1700: (raw, 992, 992), release: sim.idle}
    host = sim.host
    with tempfile.TemporaryDirectory(dir=host.ROOT / "99-临时文件") as tmp:
        ctx = host.Context(Path(tmp), dll, None, None, None, None)
        try:
            r, tol, stops = sim.simulate(
                ctx.fresh_full(), "ledge", events, seconds, step_mm=h, drag=drag,
                filtered=True, measure=True, kind="down", wall_x=edge, drop_angle=angle)
        finally:
            ctx.unload()

    crossing = np.flatnonzero(r[:, 29] >= edge)
    contact = np.flatnonzero(r[:, 28])
    c = int(crossing[0]) if len(crossing) else len(r)
    first = int(contact[0]) if len(contact) else len(r)
    start = max(c - 5, 0) if len(crossing) else 0
    end = min(first + 501, len(r))
    window = r[start:end]
    after = r[first:end]
    both = bool(len(after)) and int(np.bitwise_or.reduce(after[:, 28].astype(int))) == 3
    parked = r[-1, 9] == 0 and np.ptp(r[-250:, 12]) < .008
    ok = (len(r) == 500 * seconds and np.isfinite(r).all() and not tol and not stops and not r[-1, 33]
          and c < first < release-500 and both and after[:, 23].min() > 0
          and r[:, 5].min() > 0 and abs(r[:, 3:5]).max() < 12
          and parked and r[-1, 12] > edge + .6)
    if not ok:
        print(f"failed at {r[-1, 0]} s, angle={angle}, v={speed}, drag={drag}, h={h}", flush=True)
    return dict(drop_mm=h, angle_deg=angle, ch2=raw, drag=drag, edge_m=edge,
                entry_mps=round(r[start, 23], 3) if len(crossing) else "",
                passed=int(ok), both_landed=int(both), parked=int(parked),
                pitch_deg=round(abs(window[:, 3]).max(), 2),
                roll_deg=round(abs(window[:, 4]).max(), 2),
                yaw_delta_deg=round(np.degrees(abs(window[:, 22]-window[0, 22]).max()), 2),
                full_tilt_deg=round(abs(r[:, 3:5]).max(), 2),
                min_hip_deg=round(r[:, 5].min(), 2),
                peak_joint_Nm=round(window[:, 31].max(), 3),
                min_post_mps=round(after[:, 23].min(), 3) if len(after) else "",
                gyro_ticks=int(window[-1, 26]-window[0, 26]),
                diagonal=int(r[-1, 32]), peak_lateral_m=round(abs(r[:, 18]).max(), 3),
                final_yaw_deg=round(np.degrees(r[-1, 22]), 2),
                drops=int(r[-1, 30]), hits=int(r[-1, 24]), tolerant=tol,
                stop_ms=stops, body_contact=int(r[-1, 33]), end_s=r[-1, 0])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--oblique", action="store_true", help="include +/-15 and +/-30 degrees at 150 mm")
    group.add_argument("--nearby", action="store_true",
                        help="additional 150 mm low-speed oblique sweep only, excluding 0.6 and 1.0")
    group.add_argument("--heights", action="store_true",
                       help="additional 30, 140 and 160 mm oblique checks at 0.6 and 1 m/s")
    parser.add_argument("--csv", type=Path)
    args = parser.parse_args()
    # Interleave two different approach distances at the intermediate heights.
    cases = [(h, a, v, d) for h in (150, 130, 140, 160, 170)
             for a in ((0, 15, -15, 30, -30) if h == 150 and args.oblique else (0,))
             for v in (.6, 1., 1.5, 2., 2.5, 3.) for d in (0, 1)]
    if args.nearby:
        cases = [(150, a, i / 100, d) for a in (15, -15, 30, -30)
                 for i in range(50, 121, 5) if i not in (60, 100) for d in (0, 1)]
    elif args.heights:
        cases = [(h, a, v, d) for h in (30, 140, 160) for a in (-30, 30)
                 for v in (.6, 1.) for d in (0, 1)]
    with tempfile.TemporaryDirectory(dir=sim.host.ROOT / "99-临时文件") as tmp:
        dll = sim.host.build_full(Path(tmp))
        with ProcessPoolExecutor(max_workers=8) as pool:
            rows = list(pool.map(trial, [(dll, *case) for case in cases]))
    if args.csv:
        with args.csv.open("w", newline="", encoding="utf-8-sig") as f:
            writer = csv.DictWriter(f, fieldnames=rows[0].keys())
            writer.writeheader()
            writer.writerows(rows)
    for h, angle in sorted({(r["drop_mm"], abs(r["angle_deg"])) for r in rows}):
        group = [r for r in rows if r["drop_mm"] == h and abs(r["angle_deg"]) == angle]
        print(f"{h} mm |{angle}| deg  {sum(r['passed'] for r in group)}/{len(group)}")
    failed = [r for r in rows if not r["passed"]]
    for row in failed:
        print("FAIL", row)
    if failed:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
