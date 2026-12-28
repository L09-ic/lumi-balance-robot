"""R33 negative gate tests and transient pre-push cases, host only."""
import argparse
import csv
import math
from pathlib import Path
import tempfile
from verify_full_r25 import host, init, model, plant_sample, RISING


def posture(ctx, plant, sign, case):
    lib=ctx.fresh_full()
    rig=host.Rig(lib)
    lib.seed_imu.argtypes=[host.F]*2
    lib.inject_acc.argtypes=[host.F]*3
    s=host.Sample(*plant_sample(init(plant,sign,.158,ang=-.36,settle=0)))
    rig.s=s
    pitch=s[12]
    roll=0.
    if case=='off_plane': pitch-=sign*10*host.DEG
    if case=='too_steep': pitch=sign*69.2*host.DEG
    if case=='side': roll=6.*host.DEG
    if case=='leaning': roll=12.*host.DEG
    if case=='linkage': s[0]=.25
    if case=='moving': s[7]=.8
    s[12]=pitch
    s[13]=roll
    lib.seed_imu(pitch,roll)
    lib.inject_acc(-math.sin(pitch),math.cos(pitch)*math.sin(roll),math.cos(pitch)*math.cos(roll))
    assert rig.tick(170,host.LOW)==host.READY
    assert not lib.enabled_hips() and not lib.enabled_hubs()
    # R37 conditionally accepts these two stationary FRONT fixtures.
    # R33-R36 and rear starts retain the original rejection assertions.
    extra=(sign>0 and case in ('too_steep','side') and
           'static unsigned rise_dwell(' in (host.FULL_USER/'self_right.h').read_text(encoding='utf8'))
    if case in ('valid','changed') or extra:
        assert rig.color()==host.BLUE and rig.one(host.HIGH)==host.ENABLING
        if case=='changed':
            s[7]=1.
            assert rig.one(host.HIGH)==host.TRIPPED and rig.status()=='RISE_START'
        else:
            assert rig.one(host.HIGH)==RISING
            assert rig.one(host.LOW)==host.TRIPPED
    else:
        assert rig.color()!=host.BLUE
        reason=rig.status()
        rig.tick(10,host.HIGH)
        rig.s=host.stance()
        lib.seed_imu(0.,0.)
        lib.inject_acc(0.,0.,1.)
        rig.tick(120,host.HIGH)
        assert not lib.enabled_hips() and not lib.enabled_hubs()
        rig.check_host()
        return reason
    rig.check_host()
    return rig.status()


def squat(ctx, case):
    rig,lib=host._enter_hold(ctx)
    lib.inject_acc.argtypes=[host.F]*3
    lib.inject_acc(0.,0.,1.)
    lib.rc_set(5,host.LOW)
    assert rig.tick(520,host.HIGH)==host.HOLD
    lib.rc_set(5,host.HIGH)
    assert rig.tick(15,host.HIGH)==host.HOLD and lib.jump_phase()==1
    rig.s=host.stance(111)
    assert rig.tick(192,host.HIGH)==host.HOLD and not lib.jump_number()
    rig.s[15]=1.10 if case=='severe' else .72
    assert rig.one(host.HIGH)==host.HOLD and not lib.jump_number()
    if case=='recover':
        rig.s[15]=0.
        assert rig.tick(19,host.HIGH)==host.HOLD and not lib.jump_number()
        assert rig.one(host.HIGH)==host.HOLD and lib.jump_phase()==2
    elif case=='loss':
        assert rig.one(host.HIGH,46)==host.TRIPPED and not any(rig.out)
    elif case=='off':
        assert rig.one(host.LOW)==host.TRIPPED and not any(rig.out)
    else:
        if case=='cancel': lib.rc_set(5,host.LOW)
        assert rig.tick(5,host.HIGH)==host.HOLD and lib.jump_phase()==6
        rig.s[15]=0.
        assert rig.tick(300,host.HIGH)==host.HOLD and lib.jump_phase()==0
        assert not lib.jump_number()
        expect={'sustained':'UNSTABLE','cancel':'CANCEL','severe':'POSE'}[case]
        assert any('last_prep='+expect in line for line in host.log_lines(lib))
    rig.check_host()
    return rig.status(),lib.jump_number()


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
        wr.writerow(['side','case','result','pushes'])
        for side in (1,-1,0):
            cases=('valid changed off_plane too_steep side leaning linkage moving' if side else
                   'recover sustained cancel severe off loss')
            for name in cases.split():
                ctx=host.Context(Path(td),dll,None,None,None,None)
                try:
                    status,n=(posture(ctx,plant,side,name),0) if side else squat(ctx,name)
                    wr.writerow([side,name,status,n])
                finally:
                    ctx.unload()
    print('PASS 22 R33 boundary checks')
