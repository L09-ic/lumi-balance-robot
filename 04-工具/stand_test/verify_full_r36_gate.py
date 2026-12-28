"""R36 negative boundary checks on actual CH5/CH6 control loops."""
import argparse
import csv
import math
from pathlib import Path
import tempfile
from verify_full_r25 import host, init, model, plant_sample


def passive(ctx, plant, case):
    lib=ctx.fresh_full()
    rig=host.Rig(lib)
    rig.s=host.Sample(*plant_sample(init(plant,1,.15,settle=0)))
    pitch=rig.s[12]
    lib.seed_imu.argtypes=[host.F]*2
    lib.inject_acc.argtypes=[host.F]*3
    lib.seed_imu(pitch,0.)
    lib.inject_acc(-math.sin(pitch),0.,math.cos(pitch))
    assert rig.tick(155,host.LOW)==host.READY and rig.color()==host.BLUE
    if case=='roll':
        roll=8.6*host.DEG
        lib.seed_imu(pitch,roll)
        lib.inject_acc(-math.sin(pitch),math.cos(pitch)*math.sin(roll),math.cos(pitch)*math.cos(roll))
    if case=='tilt':
        lib.seed_imu(pitch,8.*host.DEG)
    if case=='hip':rig.s[6]=rig.s[9]=.53
    if case=='rate':rig.s[15]=.25
    if case=='gravity':lib.inject_acc(-math.sin(pitch),0.,math.cos(pitch)+.105)
    if case in ('stick','edge','early','ack'):lib.rc_set(4,1055)
    for _ in range(5 if case in ('early','ack') else 1 if case in ('edge','tilt') else 120):
        rig.one(host.LOW)
        assert rig.color()!=host.BLUE
        assert not lib.enabled_hips() and not lib.enabled_hubs()
    if case in ('early','ack'):
        lib.rc_set(4,992)
        for _ in range(13):
            rig.one(host.LOW)
            assert rig.color()!=host.BLUE
        if case=='ack':
            assert rig.one(host.LOW)==host.READY and rig.color()==host.BLUE
            assert rig.one(host.HIGH)==host.ENABLING
            lib.rc_set(4,1055)
            assert rig.one(host.HIGH)==host.TRIPPED and rig.status()=='RISE_STICK'
            assert not any(rig.out)
            return rig.status()
    rig.one(host.HIGH)
    lib.rc_set(4,992)
    rig.s[6]=rig.s[9]=rig.s[15]=0.
    lib.seed_imu(pitch,0.)
    lib.inject_acc(-math.sin(pitch),0.,math.cos(pitch))
    rig.tick(160,host.HIGH)
    assert not lib.enabled_hips() and not lib.enabled_hubs()
    rig.check_host()
    return rig.status()


def squat(ctx,case):
    rig,lib=host._enter_hold(ctx)
    lib.inject_acc.argtypes=[host.F]*3
    lib.inject_acc(0.,0.,1.)
    lib.rc_set(5,host.LOW)
    assert rig.tick(520,host.HIGH)==host.HOLD
    lib.rc_set(5,host.HIGH)
    assert rig.tick(15,host.HIGH)==host.HOLD and lib.jump_phase()==1
    rig.s=host.stance(111)
    assert rig.tick(192,host.HIGH)==host.HOLD and not lib.jump_number()
    if case=='pitch_rate':rig.s[15]=.44
    else:lib.rc_set(3,1100 if case=='height_cmd' else 1055)
    assert rig.one(host.HIGH)==host.HOLD and not lib.jump_number()
    if case=='trim_return':
        lib.rc_set(3,992)
        assert rig.tick(19,host.HIGH)==host.HOLD and not lib.jump_number()
        assert rig.one(host.HIGH)==host.HOLD and lib.jump_phase()==2
    elif case=='height_cmd':
        assert lib.jump_phase()==6
        lib.rc_set(3,992)
        assert rig.tick(160,host.HIGH)==host.HOLD and lib.jump_phase()==0
        assert not lib.jump_number()
    elif case=='off':
        assert rig.one(host.LOW)==host.TRIPPED and not any(rig.out)
    else:
        assert rig.tick(150,host.HIGH)==host.HOLD and lib.jump_phase()==6
        assert not lib.jump_number()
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
        wr.writerow(['mode','case','result'])
        for mode,cases in [('passive','roll tilt hip rate gravity stick edge early ack'),
                           ('squat','pitch_rate height_cmd trim_hold trim_return off')]:
            for case in cases.split():
                ctx=host.Context(Path(td),dll,None,None,None,None)
                try:
                    result=passive(ctx,plant,case) if mode=='passive' else squat(ctx,case)
                    wr.writerow([mode,case,result])
                finally:
                    ctx.unload()
    print('PASS 14 boundary checks')
