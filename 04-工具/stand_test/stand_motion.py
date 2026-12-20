"""Compare post-start motion from 200 ms fixed-leg trend summaries."""
import argparse
import numpy as np


def reversals(path, threshold=4):
    """Count a turn only after travelling threshold mm away from an extremum."""
    lo = hi = path[0]
    direction = count = 0
    for x in path[1:]:
        lo, hi = min(lo, x), max(hi, x)
        if direction <= 0 and x-lo >= threshold:
            count += int(direction != 0)
            direction, hi = 1, x
        elif direction >= 0 and hi-x >= threshold:
            count += int(direction != 0)
            direction, lo = -1, x
    return count


def breakaways(q, tolerance=0):
    """Screen 200 ms summaries. Equal endpoint readings do not prove zero motion."""
    hubs = np.column_stack((q["left_mm"], q["right_mm"]))
    path = q["path_mm"]

    def quiet(i):
        return np.all(np.ptp(hubs[i-2:i+1], axis=0) <= tolerance)

    # Last quiet sample, then 400 ms to move, then up to 1 s to return.
    ends = [i for i in range(2, len(q)-2) if quiet(i) and not quiet(i+1)]
    events = []
    for i in ends:
        dx = path[i+2] - path[i]
        if abs(dx) < 10:
            continue
        back = next((j for j in range(i+3, min(i+8, len(q)))
                     if (path[i+2]-path[j])*np.sign(dx) >= 10), None)
        events.append((i, back))
    return ends, events


def print_breakaways(q):
    ends, events = breakaways(q)
    print("quiet exits", len(ends), "then >=10 mm in 400 ms", len(events))
    print("ms pitch_change_400ms_deg dx_next_400ms_mm return_10mm_ms")
    for i, back in events:
        angle = np.rad2deg((q["pitch_mrad"][i]-q["pitch_mrad"][i-2])/1000)
        print(int(q["ms"][i]), round(angle, 3), int(q["path_mm"][i+2]-q["path_mm"][i]),
              int(q["ms"][back]) if back is not None else "-")


def metrics(path, heading_deg, pitch_deg):
    return [np.std(path), np.abs(np.diff(path)).sum(), reversals(path),
            np.std(heading_deg), np.ptp(heading_deg), np.std(pitch_deg)]


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("files", nargs="+")
    parser.add_argument("--start", type=float, default=15)
    parser.add_argument("--end", type=float, default=75)
    parser.add_argument("--breakaway", action="store_true",
                        help="report rapid travel after quiet hub readings (R31 and later)")
    args = parser.parse_args()
    print("path_std_mm travel_mm reversals_4mm yaw_std_deg yaw_pp_deg pitch_std_deg reversals_10mm")
    for filename in args.files:
        data = np.atleast_1d(np.genfromtxt(filename, names=True, delimiter=","))
        runs = data["dump"] if "dump" in data.dtype.names else np.ones(len(data))
        for run in np.unique(runs):
            q = data[(runs == run) & (data["ms"] >= args.start*1000)
                     & (data["ms"] < args.end*1000)]
            if (len(q) < 2 or abs(len(q)-(args.end-args.start)*5) > .01 or
                    np.any(abs(np.diff(q["ms"])-200) > 2)):
                raise ValueError(f"{filename} run {run} missing or non-contiguous data")
            print(filename, int(run), *np.round(metrics(q["path_mm"],
                  np.rad2deg(q["yaw_mrad"]/1000), np.rad2deg(q["pitch_mrad"]/1000)), 3), reversals(q["path_mm"],10))
            if args.breakaway:
                print_breakaways(q)
