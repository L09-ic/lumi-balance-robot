"""Replay the R31 handoff with synthetic motor feedback. No hardware I/O."""
import argparse, csv, math as m, tempfile
from pathlib import Path
from verify_full_r25 import host, init, model, plant_sample, RISING


def replay(dll, p, case, rear_lift=False):
    side = -1 if rear_lift or case == 'rear' else 1
    H = host.HIGH
    with tempfile.TemporaryDirectory(dir=dll.parent.parent) as folder:
        ctx = host.Context(Path(folder), dll, None, None, None, None)
        try:
            lib = ctx.fresh_full()
            rig = host.Rig(lib)
            lib.seed_imu.argtypes = [host.F]*2
            lib.inject_acc.argtypes = [host.F]*3

            def pose(s):
                rig.s = s
                lib.seed_imu(s[12], 0.)
                lib.inject_acc(-m.sin(s[12]), 0., m.cos(s[12]))

            pose(host.Sample(*plant_sample(init(p, side, .106, settle=1.2))))
            assert rig.tick(175) == host.READY
            assert rig.one(H) == host.ENABLING
            assert rig.one(H) == RISING
            assert rig.tick(150,H) == RISING
            pose(host.Sample(*plant_sample(init(p, side, .166, settle=0))))
            assert rig.tick(100,H) == RISING, rig.status()
            if rear_lift:
                # Vary only the measured lift preceding the original R31 test.
                for k in range(10):
                    mid = host.stance(125)
                    mid[12] = (-26. + .2*k)*host.DEG
                    mid[15] = 1.75
                    if case=='partial' and not k: mid[15] = .1
                    if case=='broken' and k==5: mid[15] = 0.
                    if case=='wrong': mid[15] = -1.
                    pose(mid)
                    assert rig.one(H)==RISING,rig.status()
            s = host.stance(125)
            s[12] = (-8.5 if case == 'lean' else -6)*host.DEG*side
            s[8] = s[11] = 4.*side
            if case == 'split': s[11] = 1.8
            if case == 'reverse': s[11] = -4.*side
            if case == 'fast': s[11] = s[8] = 5.3
            if case == 'hip': s[6] = 1.8
            if case == 'extended': host.set_hips(s,50,-50,50,-50)
            pose(s)
            assert rig.tick(695 if rear_lift else 705,H) == RISING, (case,rig.status())
            if case in ('low','link','drive','stick'):
                if case == 'stick': lib.rc_set(2,1500)
                assert rig.one(host.LOW if case=='low' else H,
                               {'link':46,'drive':4}.get(case,host.ERR)) == host.TRIPPED
            elif case in ('rolling','break'):
                if case == 'break':
                    s[11] = -4.*side
                    assert rig.one(H) == RISING
                    s[11] = 4.*side
                    assert rig.tick(49,H) == RISING
                else:
                    assert rig.tick(23,H) == RISING, rig.status()
                assert rig.one(H) == host.HOLD, (case,rig.status())
                assert rig.one(host.LOW) == host.TRIPPED
                return 'HOLD then OFF'
            else:
                assert rig.tick(360,H) == host.TRIPPED
                assert rig.status() == 'RISE_TIMEOUT', (case, rig.status())
            assert not any(rig.out)
            rig.check_host()
            return rig.status()
        finally:
            ctx.unload()


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--src', type=Path, required=True)
    parser.add_argument('--csv', type=Path, required=True)
    args = parser.parse_args()
    host.FULL_USER = args.src.resolve()
    with tempfile.TemporaryDirectory() as folder, args.csv.open('w', newline='') as f:
        dll = host.build_full(Path(folder))
        p = model()
        w = csv.writer(f)
        w.writerow(['case', 'result'])
        for name in 'rolling break rear split reverse fast hip extended lean low link drive stick'.split():
            w.writerow([name, replay(dll,p,name)])
    print('PASS 13 handoff checks')
