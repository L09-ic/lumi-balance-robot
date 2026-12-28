"""R40 stricter negative tests for the additional long-leg dwell.
Exercise the full 500 ms window, not just the ordinary R39 dwell.
"""
import argparse,csv,math,shutil,tempfile
from pathlib import Path
from verify_full_r25 import host,init,model,plant_sample,RISING
from verify_full_r39 import leg,pair

blocked={'silent':1,'stick':2,'pitch':3,'side':3,'lower':4,'upper':4,'sign':4,
         'ground':5,'opposite':5,'gyro':6,'hip':6,'wheel':6,'creep':6}

def check(ctx,p,side,name):
    lib=ctx.fresh_full()
    rig=host.Rig(lib)
    lib.seed_imu.argtypes=[host.F]*2
    lib.inject_acc.argtypes=[host.F]*3
    l,a=leg(*pair)
    rig.s=s=host.Sample(*plant_sample(init(p,side,l,a,0)))
    hi,lo=(0,1) if side>0 else (1,0)
    def put(i,q):
        s[i]=(1 if i%3==0 else -1)*q*host.DEG
    for n in (0,3):
        put(n+hi,91)
        put(n+lo,20)
    def pose(angle,roll=0):
        s[12],s[13]=angle,roll
        lib.seed_imu(angle,roll)
        lib.inject_acc(-math.sin(angle),math.cos(angle)*math.sin(roll),math.cos(angle)*math.cos(roll))
    angle=s[12]
    pose(angle)
    if name=='upper':put(hi,94.2)
    if name=='lower':put(lo,15.8)
    if name=='sign':s[hi]*=-1
    if name=='side':pose(angle,10.5*host.DEG)
    if name=='pitch':pose(side*28*host.DEG)
    if name=='opposite':pose(-angle)
    if name=='ground':pose(angle+side*10*host.DEG)
    if name=='stick':lib.rc_set(2,1150)
    if name=='gyro':s[16]=.24
    if name=='hip':s[6]=.55
    if name=='wheel':s[8]=2.5
    if name in blocked:
        for k in range(550):
            if name=='creep':put(lo,20+3*math.sin(k*.034))
            rig.one(host.LOW,1 if name=='silent' else 0)
            assert rig.color()!=host.BLUE
        reason=rig.status()
        assert lib.test_hint()==blocked[name],(reason,lib.test_hint())
        rig.one(host.HIGH)
        rig.s=host.stance()
        lib.seed_imu(0.,0.)
        lib.inject_acc(0.,0.,1.)
        lib.rc_set(2,992)
        rig.tick(160,host.HIGH)
        assert not lib.enabled_hips() and not lib.enabled_hubs()
        rig.check_host()
        return reason
    assert rig.tick(360,host.LOW)==host.READY and rig.color()==host.BLUE
    assert not lib.test_hint() and not lib.enabled_hips() and not lib.enabled_hubs()
    if name in ('early','dwell'):
        lib.rc_set(3,1150)
        rig.one(host.LOW)
        lib.rc_set(3,992)
        for k in range(249):
            rig.one(host.LOW)
            assert rig.color()!=host.BLUE
        if name=='dwell':
            assert rig.one(host.LOW)==host.READY and rig.color()==host.BLUE
            rig.check_host()
            return rig.status()
    if name=='edge':s[15]=.31
    if name=='moved':pose(angle+3*host.DEG)
    if name in ('early','edge','moved'):
        rig.one(host.HIGH)
        s[15]=0
        pose(angle)
        rig.tick(100,host.HIGH)
        assert not lib.enabled_hips() and not lib.enabled_hubs()
        rig.check_host()
        return 'NO_RETRY'
    assert rig.one(host.HIGH)==host.ENABLING
    if name=='ack':put(hi,88)
    if name=='ack_wheel':s[8]=2.6
    if name in ('ack','ack_wheel'):
        assert rig.one(host.HIGH)==host.TRIPPED and rig.status()=='RISE_START'
    else:
        assert rig.one(host.HIGH)==RISING
        for _ in range(99 if name=='stuck' else 12):
            assert rig.one(host.HIGH)==RISING
            for n in (0,3):
                assert rig.out[n+hi]*s[n+hi]<=.006
                assert rig.out[n+lo]*s[n+lo]>=-.006
                assert abs(rig.out[n+2])<.01
        if name=='drift':put(lo,18.8)
        if name=='outward':put(hi,92.2)
        assert rig.one(host.LOW if name=='off' else host.HIGH,
                       {'loss':46,'imu':5}.get(name,host.ERR))==host.TRIPPED
        assert rig.status()==dict(stuck='RISE_HIP',drift='RISE_HIP',outward='RISE_HIP',
                                  off='CH6',loss='SBUS',imu='IMU')[name],rig.status()
    assert not any(rig.out)
    reason=rig.status()
    rig.tick(100,host.HIGH)
    assert lib.off_status()==63 and lib.enabled_hips()==4 and lib.enabled_hubs()==2
    rig.check_host()
    return reason

if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('--src',type=Path,required=True)
    ap.add_argument('--csv',type=Path,required=True)
    args=ap.parse_args()
    plant=model()
    cases=list(blocked)+'early dwell edge moved ack ack_wheel stuck drift outward off loss imu'.split()
    with tempfile.TemporaryDirectory() as td,args.csv.open('w',newline='') as f:
        src=Path(td)/'User'
        shutil.copytree(args.src,src)
        if 'lights_wait_hint(' in (src/'lights.c').read_text():
            with (src/'lights.c').open('a') as c:c.write('\nunsigned test_hint(void){return hint;}\n')
        else:
            # R41 keeps the same rejection code for UART only.
            with (src/'stand.c').open('a') as c:
                c.write('\nunsigned test_hint(void){return indicator==LED_WAIT ? wait_hint : 0U;}\n')
        host.FULL_USER=src.resolve()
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
    print('PASS',2*len(cases),'R40 long-dwell checks')
