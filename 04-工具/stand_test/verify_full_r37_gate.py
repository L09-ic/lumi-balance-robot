"""R37 extended front gate: edge, ACK, sensor validity, no automatic retries."""
import argparse
import csv
import math
from pathlib import Path
import tempfile
from verify_full_r25 import host, init, model, plant_sample, RISING


def test(ctx,plant,case):
    lib=ctx.fresh_full()
    rig=host.Rig(lib)
    lib.seed_imu.argtypes=[host.F]*2
    lib.inject_acc.argtypes=[host.F]*3
    rig.s=s=host.Sample(*plant_sample(init(plant,1,.158,ang=-.36,settle=0)))
    def pose(p=69.2,r=0.):
        s[12]=p*host.DEG
        s[13]=r*host.DEG
        lib.seed_imu(s[12],s[13])
        lib.inject_acc(-math.sin(s[12]),math.cos(s[12])*math.sin(s[13]),
                       math.cos(s[12])*math.cos(s[13]))
    pose()
    if case=='pitch':pose(69.6)
    if case=='roll':pose(67.6,8.6)
    if case=='both':pose(69.1,6.)
    if case=='contact':
        alt=plant_sample(init(plant,1,.15,ang=0,settle=0))
        for i in range(6):s[i]=alt[i]
    if case=='gyro':s[16]=.16
    if case=='hip':s[6]=.32
    if case=='wheel':s[8]=1.3
    if case=='stick':lib.rc_set(4,1055)
    if case=='gravity':lib.inject_acc(-.935,.07,.355)
    # Stock 6620s can stay silent until enable. Exercise the wheel
    # check here with passive feedback, separately at ACK on silent hubs.
    assert rig.tick(170,host.LOW,0 if case=='wheel' else host.ERR)==host.READY
    assert not lib.enabled_hips() and not lib.enabled_hubs()
    if case in ('pitch','roll','both','contact','gyro','hip','wheel','stick','gravity'):
        assert rig.color()!=host.BLUE
        result=rig.status()
        rig.one(host.HIGH)
        s[6]=s[8]=s[16]=0.
        lib.rc_set(4,992)
        pose()
        rig.tick(150,host.HIGH)
        assert not lib.enabled_hips() and not lib.enabled_hubs()
        rig.check_host()
        return result
    assert rig.color()==host.BLUE
    if case in ('first_rate','first_gravity','first_gap','first_combo'):
        if case=='first_rate':s[16]=.16
        if case=='first_gravity':lib.inject_acc(-.935,.055,.355)
        if case=='first_combo':pose(69.,6.)
        if case=='first_gap':pose(68.7)
        if case=='first_gap':
            # Simulate a leg mismatch at the ACK instead of stale passive CAN.
            assert rig.one(host.HIGH)==host.ENABLING
            alt=plant_sample(init(plant,1,.15,ang=0,settle=0))
            for i in range(6):s[i]=alt[i]
            assert rig.one(host.HIGH)==host.TRIPPED and not any(rig.out)
            assert rig.status()=='RISE_START'
        else:
            assert rig.one(host.LOW)==host.READY and rig.color()!=host.BLUE
            assert rig.status()==dict(first_rate='WAIT_GYRO',first_gravity='WAIT_GRAVITY',
                                     first_combo='WAIT_PITCH')[case],rig.status()
        rig.check_host()
        return rig.status()
    if case in ('reset','early','edge'):
        lib.rc_set(4,1055)
        if case=='edge':
            rig.one(host.HIGH)
        else:
            rig.one(host.LOW)
            lib.rc_set(4,992)
            assert rig.tick(89,host.LOW)==host.READY and rig.color()!=host.BLUE
            if case=='reset':
                assert rig.one(host.LOW)==host.READY and rig.color()==host.BLUE
                rig.check_host()
                return 'READY_180MS'
            rig.one(host.HIGH)
        lib.rc_set(4,992)
        rig.tick(150,host.HIGH)
        assert not lib.enabled_hips() and not lib.enabled_hubs()
        rig.check_host()
        return 'NO_RETRY'
    assert rig.one(host.HIGH)==host.ENABLING
    if case in ('ack','ack_wheel'):
        if case=='ack':s[6]=.32
        else:s[8]=1.3
        assert rig.one(host.HIGH)==host.TRIPPED and rig.status()=='RISE_START'
    else:
        assert rig.one(host.HIGH)==RISING
        if case=='off':
            assert rig.one(host.LOW)==host.TRIPPED
        else:
            if case=='late':assert rig.tick(26,host.HIGH)==RISING
            lib.inject_acc(.78 if case=='inverted' else -.78,.27 if case=='lateral' else 0.,
                           .12 if case=='z_low' else .19)
            if case in ('repeat','single'):
                assert rig.one(host.HIGH)==RISING
                if case=='single':
                    pose()
                    assert rig.one(host.HIGH)==RISING
                    assert rig.one(host.LOW)==host.TRIPPED and not any(rig.out)
                    rig.check_host()
                    return 'RECOVERED_THEN_OFF'
            assert rig.one(host.HIGH,5 if case=='stale' else host.ERR)==host.TRIPPED
            assert rig.status()=='IMU'
    assert not any(rig.out)
    result=rig.status()
    pose()
    s[6]=s[8]=0.
    end=rig.tick(100,host.HIGH)
    assert end==host.TRIPPED or (case=='off' and end in (host.MONITOR,host.READY))
    assert lib.off_status()==63 and lib.enabled_hips()==4 and lib.enabled_hubs()==2
    rig.check_host()
    return result


if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('--src',type=Path,required=True)
    ap.add_argument('--csv',type=Path,required=True)
    args=ap.parse_args()
    host.FULL_USER=args.src.resolve()
    plant=model()
    cases='pitch roll both contact gyro hip wheel stick gravity reset early edge ack ack_wheel off single repeat z_low inverted lateral stale late first_rate first_gravity first_gap first_combo'.split()
    with tempfile.TemporaryDirectory() as td,args.csv.open('w',newline='') as f:
        dll=host.build_full(Path(td))
        wr=csv.writer(f)
        wr.writerow(['case','result'])
        for case in cases:
            ctx=host.Context(Path(td),dll,None,None,None,None)
            try:
                wr.writerow([case,test(ctx,plant,case)])
            except AssertionError as e:
                raise AssertionError(case) from e
            finally:
                ctx.unload()
    print('PASS',len(cases),'R37 boundary checks')
