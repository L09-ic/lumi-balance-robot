"""R34 CH6 passive dwell tests, including attempted starts on invalid samples."""
import argparse
import csv
import math
from pathlib import Path
import tempfile
from verify_full_r25 import host, init, model, plant_sample


def check(ctx, plant, side, case):
    lib=ctx.fresh_full()
    rig=host.Rig(lib)
    rig.s=host.Sample(*plant_sample(init(plant,side,.15,settle=0)))
    pitch=rig.s[12]
    lib.seed_imu.argtypes=[host.F]*2
    lib.inject_acc.argtypes=[host.F]*3
    lib.seed_imu(pitch,0.)
    lib.inject_acc(-math.sin(pitch),0.,math.cos(pitch))
    assert rig.tick(155,host.LOW)==host.READY and rig.color()==host.BLUE
    if case=='edge':
        rig.s[15]=.25
        rig.one(host.HIGH)
    else:
        for k in range(100):
            rig.s[15]=.25 if (case=='gyro' or case=='burst' and k%12<2 or
                              case in ('early','clean') and k==0) else 0.
            rig.s[6]=.51 if case=='hip' else 0.
            if case=='gravity':
                lib.inject_acc(-math.sin(pitch),0.,math.cos(pitch)+.105)
            if case=='stick':
                lib.rc_set(4,host.HIGH)
            rig.one(host.LOW)
            if case in ('early','clean'):
                if k<8: assert rig.color()!=host.BLUE
                if case=='early' and k==6: break
                if case=='clean' and k==8:
                    assert rig.color()==host.BLUE
                    assert rig.one(host.HIGH)==host.ENABLING
                    return rig.status()
            else:
                assert rig.color()!=host.BLUE
        rig.one(host.HIGH)
    assert not lib.enabled_hips() and not lib.enabled_hubs()
    rig.s[15]=rig.s[6]=0.
    lib.rc_set(4,992)
    lib.inject_acc(-math.sin(pitch),0.,math.cos(pitch))
    rig.tick(160,host.HIGH)
    assert not lib.enabled_hips() and not lib.enabled_hubs()
    rig.check_host()
    return rig.status()


if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('--src',type=Path,required=True)
    ap.add_argument('--csv',type=Path,required=True)
    args=ap.parse_args()
    host.FULL_USER=args.src.resolve()
    plant=model()
    with tempfile.TemporaryDirectory() as td,args.csv.open('w',newline='') as f:
        dll=host.build_full(Path(td))
        wr=csv.writer(f)
        wr.writerow(['side','case','result'])
        for side in (1,-1):
            for case in ('edge','early','clean','gyro','hip','gravity','burst','stick'):
                ctx=host.Context(Path(td),dll,None,None,None,None)
                try:
                    wr.writerow([side,case,check(ctx,plant,side,case)])
                finally:
                    ctx.unload()
    print('PASS 16 R34 passive dwell checks')
