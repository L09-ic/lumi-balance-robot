"""Paired fixed-leg yaw tests. Uses production C with simulated I/O, no hardware."""
import ctypes as ct
import os
from pathlib import Path
import tempfile
import numpy as np
import verify as v
import verify_chatter as model
from verify_sway import push_trials
from stand_motion import metrics, reversals

# Cover all ten chatter plants with varied fore/aft COM offsets.
PLANTS = [(4,-4),(1,-4),(3,0),(7,-5),(6,-4),(9,0),
          (0,0),(2,3),(5,-3),(8,4),(1,0),(4,3),
          (0,-4),(1,2),(2,-2),(3,-3),(4,0),(5,4),(6,0),(7,1),(8,-4),(9,3)]


def compare(revision, seconds=30, high_friction=False):
    results = []
    with tempfile.TemporaryDirectory() as folder:
        v.build(folder, fixed=True, revision=revision)
        lib = ct.CDLL(str(Path(folder)/"test.dll"))
        try:
            cases, plants = model.CASES, PLANTS
            if high_friction:
                # Synthetic breakaway coefficients, not measured tire forces.
                cases = [dict(o, wheel=w) for w in (.34,.40) for o in cases]
                plants = [(i,-3) for i in range(len(cases))]
            for case, com in plants:
                yaw = []
                d, why = model.trial(lib, seconds=seconds, com=com/1000,
                                     yaw_trace=yaw, **cases[case])
                assert len(d)==500*seconds and why=="STAND", (case, com, len(d), why)
                # Last ten seconds. Integrate signed hub speed over 40 ms.
                tail = d[-5000:]
                travel = tail[:,10:12].reshape(-1,20,2).sum(axis=1)*v.DT*68
                left, right = (abs(travel)>.5).T
                ripple = model.stats(d)[4:6].mean()  # last 4 s, rad/s
                heading = np.unwrap(yaw[-5000:],period=360.)
                row = [np.ptp(heading), np.mean(abs(heading)), np.ptp(tail[:,2]),
                       np.ptp(tail[:,1]), np.ptp(tail[:,4]), ripple,
                       (left & ~right).sum(), (right & ~left).sum(),
                       np.mean(abs(travel[:,0]-travel[:,1])),
                       np.abs(np.diff(tail[19::20,2])).sum(),
                       np.abs(np.diff(tail[19::20,1])).sum(),
                       np.std(tail[:,3])]
                if seconds >= 75:
                    # Match the 200 ms trend tick and signed millimetre truncation.
                    window = slice(7599,37500,100)
                    path = np.trunc(d[window,2])
                    row += metrics(path, np.array(yaw)[window], d[window,4])
                    row += [reversals(path, 10), np.ptp(path), np.ptp(d[window,1])]
                print(revision, case, com, *np.round(row,4), flush=True)
                results.append(row)
        finally:
            if os.name=="nt":
                import _ctypes
                _ctypes.FreeLibrary(lib._handle)
    return np.array(results)


if __name__=="__main__":
    import argparse
    parser=argparse.ArgumentParser()
    parser.add_argument("--push",action="store_true")
    parser.add_argument("--revisions",type=int,nargs=2,default=(30,31),choices=(30,31,32,33,34,35,36,37,38,39,40,41,42))
    parser.add_argument("--seconds",type=int,choices=(30,75),default=30)
    parser.add_argument("--high-friction",action="store_true",
                        help="use two extra breakaway settings for standing trials only")
    args=parser.parse_args()
    print("rev plant com_mm yaw_pp_deg mean_abs_yaw_deg path_pp_mm body_pp_mm "
          "pitch_pp_deg hub_ripple_rad_s left_only right_only mean_abs_diff_mm path_travel_mm body_travel_mm speed_std_mm_s"
          + (" path_std_60 travel_60 turns_60 yaw_std_60 yaw_pp_60 pitch_std_60 turns_10mm_60 path_pp_60 body_pp_60" if args.seconds==75 else ""))
    baseline, candidate = (compare(rev,args.seconds,args.high_friction) for rev in args.revisions)
    for rev, data in zip(args.revisions,(baseline,candidate)):
        print("mean",rev,data.mean(axis=0).round(4))
    print("lower yaw in",sum(candidate[:,0]<baseline[:,0]),"of",len(baseline))
    print("lower wheel mismatch in",sum(candidate[:,8]<baseline[:,8]),"of",len(baseline))
    print("lower path travel in",sum(candidate[:,9]<baseline[:,9]),"of",len(baseline))
    if args.seconds == 75:
        for label, col in (("travel",13),("10 mm turns",18),("position spread",12),("yaw span",16)):
            delta = candidate[:,col] - baseline[:,col]
            print("15-75 s",label,"lower / equal / higher:",(delta<0).sum(),(delta==0).sum(),(delta>0).sum())
    if args.push:
        a,b = (push_trials(rev) for rev in args.revisions)
        print("held",sum(a.values()),sum(b.values()),"of",len(a))
        print("lost", [key for key in a if a[key] and not b[key]])
