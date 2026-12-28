"""R39 swept wheel qualification, cancellation and stalled-fold checks."""
import argparse
import csv
import math
from pathlib import Path
import tempfile
from verify_full_r39 import leg, pair
from verify_full_r25 import host, init, model, plant_sample, RISING


def check(ctx,plant,side,case):
    lib=ctx.fresh_full()
    rig=host.Rig(lib)
    lib.seed_imu.argtypes=[host.F]*2
    lib.inject_acc.argtypes=[host.F]*3
    length,angle=leg(*pair)
    rig.s=s=host.Sample(*plant_sample(init(plant,side,length,angle,0)))
    hi,lo=(0,1) if side>0 else (1,0)
    def put(i,degrees):
        s[i]=degrees*host.DEG*(1 if i%3==0 else -1)
    for i in (0,3):
        put(i+hi,87)
        put(i+lo,24)
    def pose(p,r=0.):
        s[12]=p
        s[13]=r
        lib.seed_imu(p,r)
        lib.inject_acc(-math.sin(p),math.cos(p)*math.sin(r),math.cos(p)*math.cos(r))
    p=s[12]
    pose(p)
    if case=='out':put(lo,22.4)
    if case=='upper':put(hi,88.6)
    if case=='wrong_sign':s[hi]*=-1
    if case=='peer':put(hi,55)
    if case=='other':put(lo+3,44)
    if case=='reverse':pose(-p)
    if case=='new_joint':
        put(3+hi,84)
        put(3+lo,45)
    if case=='stuck_low':
        put(hi,84)
        put(hi+3,84)
    if case=='stuck_high':
        put(lo,27)
        put(lo+3,27)
    if case=='side':pose(p,6.2*host.DEG)
    if case=='gap':pose(p-side*4.*host.DEG)
    if case=='rate':s[15]=.24
    if case=='hip':s[6]=.5
    if case=='stick':lib.rc_set(3,1100)
    for k in range(180):
        if case=='burst':s[15]=.25 if k%12<2 else 0.
        if case=='pair':s[6]=s[9]=.51 if k%10<4 else 0.
        if case=='triple':s[6]=s[7]=s[9]=.50 if k%30<7 else 0.
        rig.one(host.LOW)
        if case in blocked:assert rig.color()!=host.BLUE
    assert not lib.enabled_hips() and not lib.enabled_hubs()
    if case in blocked or case in ('edge','early','dwell'):
        if case in blocked:
            reason=rig.status()
        else:
            assert rig.color()==host.BLUE
            lib.rc_set(3,1100)
            if case!='edge':
                rig.one(host.LOW)
                lib.rc_set(3,992)
                assert rig.tick(79,host.LOW)==host.READY and rig.color()!=host.BLUE
                if case=='dwell':
                    assert rig.one(host.LOW)==host.READY and rig.color()==host.BLUE
                    rig.check_host()
                    return 'READY_160MS'
            reason='NO_RETRY'
        rig.one(host.HIGH)
        lib.rc_set(3,992)
        rig.s=host.stance()
        lib.seed_imu(0.,0.)
        lib.inject_acc(0.,0.,1.)
        rig.tick(150,host.HIGH)
        assert not lib.enabled_hips() and not lib.enabled_hubs()
        rig.check_host()
        return reason
    assert rig.color()==host.BLUE
    assert rig.one(host.HIGH)==host.ENABLING
    if case=='new_joint':put(hi+3,87);put(lo+3,24)
    if case=='ack':put(hi,89)
    if case=='wheel':s[8]=3.
    if case in ('new_joint','ack','wheel'):
        assert rig.one(host.HIGH)==host.TRIPPED and rig.status()=='RISE_START'
    else:
        assert rig.one(host.HIGH)==RISING
        for _ in range(99 if case.startswith('stuck') else 12):
            assert rig.one(host.HIGH)==RISING
            for n in (0,3):
                assert rig.out[n+hi]*s[n+hi]<=.006
                assert rig.out[n+lo]*s[n+lo]>=-.006
            assert abs(rig.out[2])<.01 and abs(rig.out[5])<.01
        if case=='drift':put(lo,22.8)
        if case=='outward':put(hi,88.2)
        if case=='stick_hot':lib.rc_set(3,1150)
        assert rig.one(host.LOW if case=='off' else host.HIGH,
                       {'loss':46,'imu':5}.get(case,host.ERR))==host.TRIPPED
        assert rig.status()==dict(stuck_low='RISE_HIP',stuck_high='RISE_HIP',outward='RISE_HIP',drift='RISE_HIP',off='CH6',
                                  loss='SBUS',imu='IMU',stick_hot='RISE_STICK')[case],rig.status()
    assert not any(rig.out)
    reason=rig.status()
    lib.rc_set(3,992)
    rig.tick(100,host.HIGH)
    assert lib.off_status()==63 and lib.enabled_hips()==4 and lib.enabled_hubs()==2
    rig.check_host()
    return reason


blocked='out upper reverse wrong_sign peer other side gap rate hip stick burst pair triple'.split()
if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('--src',type=Path,required=True)
    ap.add_argument('--csv',type=Path,required=True)
    args=ap.parse_args()
    host.FULL_USER=args.src.resolve()
    plant=model()
    cases=blocked+'edge early dwell new_joint ack wheel stuck_low stuck_high drift outward off loss imu stick_hot'.split()
    with tempfile.TemporaryDirectory() as td,args.csv.open('w',newline='') as f:
        dll=host.build_full(Path(td))
        wr=csv.writer(f)
        wr.writerow(['side','case','result'])
        for side in (1,-1):
            for case in cases:
                ctx=host.Context(Path(td),dll,None,None,None,None)
                try:
                    wr.writerow([side,case,check(ctx,plant,side,case)])
                except AssertionError as e:
                    raise AssertionError((side,case)) from e
                finally:
                    ctx.unload()
    print('PASS',2*len(cases),'R39 boundary checks')
