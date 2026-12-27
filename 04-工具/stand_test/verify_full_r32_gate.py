"""R32 synthetic squat faults near the exact takeoff boundary, no hardware."""
import argparse
import csv
from pathlib import Path
import tempfile
import verify_full_state as host

H=host.HIGH


def check(ctx,case):
    rig,lib=host._enter_hold(ctx)
    lib.inject_acc.argtypes=[host.F]*3
    lib.inject_acc(0.,0.,1.)
    lib.rc_set(5,host.LOW)
    assert rig.tick(520,H)==host.HOLD
    lib.rc_set(5,H)
    assert rig.tick(15,H)==host.HOLD and lib.jump_phase()==1
    rig.s=host.stance(111)
    # Prepare through tick 192. Without disturbance tick 194 fires the pulse.
    assert rig.tick(191,H)==host.HOLD and not lib.jump_number()
    if case in ('late_hip','late_wheel','lost','low','cancel'):
        err=8 if case=='late_wheel' else 1
        assert rig.tick(2,H,err)==host.HOLD
        assert lib.jump_phase()==1 and not lib.jump_number()
        if case=='lost':
            assert rig.one(H,err)==host.TRIPPED and rig.status()=='JUMP_FB'
        elif case=='low':
            assert rig.one(host.LOW)==host.TRIPPED
        elif case=='cancel':
            lib.rc_set(5,host.LOW)
            assert rig.tick(150,H)==host.HOLD and not lib.jump_phase()
        else:
            assert rig.tick(19,H)==host.HOLD and not lib.jump_number()
            assert rig.one(H)==host.HOLD and lib.jump_phase()==2
    elif case in ('single','repeat','axis','large','vibration','pose'):
        z={'axis':-.8,'large':3.5,'vibration':1.32,'pose':2.1}.get(case,2.65)
        assert rig.one(H)==host.HOLD
        lib.inject_acc(0.,0.,z)
        if case in ('axis','large'):
            assert rig.one(H)==host.TRIPPED and rig.status()=='IMU'
        elif case=='repeat':
            assert rig.one(H)==host.HOLD
            assert rig.one(H)==host.TRIPPED and rig.status()=='IMU'
        elif case=='single':
            assert rig.one(H)==host.HOLD and lib.jump_phase()==1
            lib.inject_acc(0.,0.,1.)
            assert rig.tick(19,H)==host.HOLD and not lib.jump_number()
            assert rig.one(H)==host.HOLD and lib.jump_phase()==2
        else:
            assert rig.tick(145,H)==host.HOLD and lib.jump_phase() in (0,6)
            assert not lib.jump_number()
    else:
        assert rig.tick(2,H)==host.HOLD and lib.jump_phase()==2
        if case=='push_loss':
            assert rig.tick(2,H,1)==host.TRIPPED and rig.status()=='JUMP_FB'
        else:
            assert rig.tick(11,H)==host.HOLD and lib.jump_phase()==2
            if case!='encoder_noise': rig.s=host.stance(112)
            if case in ('late_motion','noise_only','small'):
                rig.s=host.stance(111.20 if case!='noise_only' else 111)
                if case!='small': lib.inject_acc(0.,0.,2.)
            rig.s[6],rig.s[7]=-.5,.5
            if case!='one_leg':
                rig.s[9],rig.s[10]=-.5,.5
            if case in ('progress','late_motion'):
                assert rig.tick(3,H)==host.HOLD and lib.jump_phase()==2
            assert rig.one(H)==host.HOLD and lib.jump_phase()==5
            assert max(abs(x) for x in rig.out)<=5.2
    if lib.read_state()==host.TRIPPED:
        assert not any(rig.out)
    if case not in ('single','late_hip','late_wheel','push_loss','one_leg','encoder_noise','progress','noise_only','small','late_motion'):
        assert not lib.jump_number()
    rig.check_host()
    return rig.status(),lib.jump_phase(),lib.jump_number()


if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('--src',type=Path,required=True)
    ap.add_argument('--csv',type=Path,required=True)
    args=ap.parse_args()
    host.FULL_USER=args.src.resolve()
    cases='late_hip late_wheel lost low cancel single repeat axis large vibration pose push_loss one_leg encoder_noise progress noise_only small late_motion'.split()
    with tempfile.TemporaryDirectory() as td,args.csv.open('w',newline='') as f:
        dll=host.build_full(Path(td))
        w=csv.writer(f)
        w.writerow(['case','state','phase','launches'])
        for case in cases:
            ctx=host.Context(Path(td),dll,None,None,None,None)
            try:
                w.writerow([case,*check(ctx,case)])
            finally:
                ctx.unload()
    print('PASS',len(cases),'boundary cases')
