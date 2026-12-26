"""R28 low-switch qualification, ready light and fail-closed replay at 500 Hz."""
import argparse,csv,math as m,tempfile
from pathlib import Path
from verify_full_r25 import host,init,model,plant_sample,RISING

def trial(dll,sign,name,p):
    with tempfile.TemporaryDirectory(dir=dll.parent.parent) as td:
        ctx=host.Context(Path(td),dll,None,None,None,None)
        try:
            lib=ctx.fresh_full()
            rig=host.Rig(lib)
            lib.seed_imu.argtypes=[host.F]*2
            lib.inject_acc.argtypes=[host.F]*3
            def pose(left=.106,right=.200,offset=0.,roll=0.):
                sa=plant_sample(init(p,sign,left,settle=0))
                sb=plant_sample(init(p,sign,right,settle=0))
                rig.s=host.Sample(*sa)
                for j in (3,4):rig.s[j]=sb[j]
                pitch=sign*(max(abs(sa[12]),abs(sb[12]))+offset*host.DEG)
                roll*=host.DEG
                rig.s[12]=pitch;rig.s[13]=roll
                lib.seed_imu(pitch,roll)
                lib.inject_acc(-m.sin(pitch),m.sin(roll)*m.cos(pitch),m.cos(roll)*m.cos(pitch))
            def never_enabled():
                assert not lib.enabled_hips() and not lib.enabled_hubs() and not any(rig.out)
                rig.check_host()
            pose()
            reason=None
            if name=='gap_high':pose(offset=-11);reason='WAIT_GROUND'
            if name=='gap_low':pose(offset=7);reason='WAIT_GROUND'
            if name=='side':pose(roll=10);reason='WAIT_ROLL'
            if name=='pitch':pose(offset=9);reason='WAIT_PITCH'
            if name=='geometry':rig.s[0]=.23;reason='WAIT_LINKAGE'
            if name=='stick':lib.rc_set(3,1200);reason='WAIT_STICK'
            if name=='hip':rig.s[7]=.6;reason='WAIT_HIP'
            if name=='wheel':rig.s[8]=2.1;reason='WAIT_WHEEL'
            if name=='gyro':reason='WAIT_GYRO'
            if name=='gravity':
                lib.inject_acc(-sign*.55,0.,.6)
                reason='WAIT_GRAVITY'
            if reason:
                # ERR=45 models two passive 6620 hubs silent to 0xCC.
                # Use live status frames for the pre-arm wheel-speed test.
                rig.tick(180,host.LOW,0 if name=='wheel' else host.ERR)
                if name=='gyro':
                    rig.s[16]=.35
                    rig.one(host.LOW)
                assert rig.status()==reason and rig.color()!=host.BLUE,(name,rig.status())
                if name=='geometry':pose()
                rig.tick(3,host.HIGH)
                lib.rc_set(3,992)
                rig.s=host.stance()
                lib.seed_imu(0.,0.);lib.inject_acc(0.,0.,1.)
                rig.tick(200,host.HIGH)
                never_enabled()
                return reason
            if name=='jitter':
                for i in range(180):
                    pose(offset=1.5*m.sin(i*.17),roll=1.8*m.sin(i*.11))
                    rig.s[6]=.12*m.sin(i*.23)
                    rig.one(host.LOW)
            else:rig.tick(180,host.LOW)
            ready='FRONT_READY' if sign>0 else 'REAR_READY'
            assert rig.status()==ready and rig.color()==host.BLUE,rig.status()
            never_enabled()
            if name=='interrupted':
                rig.s[9]=.7
                rig.tick(9,host.LOW)
                assert rig.color()!=host.BLUE
                pose()
                rig.tick(49,host.LOW)
                assert rig.color()!=host.BLUE
                rig.one(host.HIGH)
                never_enabled()
                return 'Dwell reset'
            if name=='link':
                rig.one(host.LOW,46)
                rig.tick(100,host.HIGH)
                never_enabled()
                return 'Loss reset'
            assert rig.one(host.HIGH)==host.ENABLING
            if name in ('ack_move','ack_wheel'):
                if name=='ack_move':rig.s[9]=.7
                else:rig.s[8]=4.
                assert rig.one(host.HIGH)==host.TRIPPED and rig.status()=='RISE_START'
            else:
                peak=0.
                for _ in range(260):
                    assert rig.one(host.HIGH)==RISING,rig.status()
                    peak=max(peak,abs(rig.out[2]),abs(rig.out[5]))
                assert peak<.01
                if name=='align':
                    pose(.166,.166)
                    assert rig.tick(20,host.HIGH)==RISING
                    assert all(rig.out[j]*sign>.04 for j in (2,5))
                    assert rig.one(host.LOW)==host.TRIPPED
                else:
                    rig.tick(80,host.HIGH)
                    assert rig.status()=='RISE_FOLD' and lib.read_state()==host.TRIPPED
            assert not any(rig.out)
            rig.tick(100,host.HIGH)
            assert lib.off_status()==63 and not lib.read_hot()
            assert lib.enabled_hips()==4 and lib.enabled_hubs()==2
            rig.check_host()
            return ready
        finally:ctx.unload()

if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('--src',type=Path,required=True)
    ap.add_argument('--csv',type=Path,required=True)
    args=ap.parse_args()
    host.FULL_USER=args.src.resolve()
    with tempfile.TemporaryDirectory() as td,args.csv.open('w',newline='') as f:
        dll=host.build_full(Path(td))
        p=model()
        w=csv.writer(f)
        w.writerow(['side','case','expected_status'])
        for s in [1,-1]:
            for name in ['gap_high','gap_low','side','pitch','geometry','stick','hip','wheel','gyro','gravity',
                         'interrupted','link','ack_move','ack_wheel','jitter','align','stuck']:
                w.writerow([s,name,trial(dll,s,name,p)])
    print('PASS 34 gate checks')

