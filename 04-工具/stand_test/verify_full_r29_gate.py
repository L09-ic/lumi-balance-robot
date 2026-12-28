"""R29 one-shot jump and stop interlocks. Synthetic poses, no attached hardware."""
import argparse, csv, tempfile, ctypes as ct
from pathlib import Path
import verify_full_state as h
H=h.HIGH
L=h.LOW
faults={'CH6':h.ERR,'stop':h.ERR,'sbus':46,'failsafe':3,'frame':47,'rc_age':2,'CAN':4,
        'TX':55,'IMU':5,'late':51,'feedback':1}
blocked=['high_boot','middle','short_low','glitch','same_frame','no_power','hot','low_battery',
         'throttle','turn','height','lean','speed','asymmetric','cancel','timeout','change']
def check(ctx,mode,phase):
    rig,lib=h._enter_hold(ctx)
    ramped='#define JUMP_STALL_TICKS ' in (h.FULL_USER/'stand.h').read_text(encoding='utf-8')
    lib.inject_acc.argtypes=[h.F]*3
    lib.inject_acc(0,0,1)
    lib.jump_status.restype=ct.c_char_p
    lib.rc_set(5,H if mode=='high_boot' else h.MID if mode in ('short_low','middle') else L)
    assert rig.tick(520,H)==h.HOLD
    if mode=='short_low':
        lib.rc_set(5,L);rig.tick(90,H)
    for key,ch in [('throttle',2),('turn',4),('height',3)]:
        if mode==key:lib.rc_set(ch,H)
    if mode=='lean':
        rig.s[15]=1.0;rig.tick(72,H);rig.s[15]=0.
    if mode=='speed':rig.s[8]=rig.s[11]=21.
    lib.rc_set(5,H)
    err={'low_battery':56,'no_power':57,'hot':58,'same_frame':59}.get(mode,h.ERR)
    assert rig.tick(12 if mode=='glitch' else 18,H,err)==h.HOLD
    if mode=='glitch':lib.rc_set(5,h.MID)
    if mode=='cancel':lib.rc_set(5,L)
    if mode=='change':lib.rc_set(2,H)
    if mode in blocked:
        if mode=='asymmetric':
            rig.s=h.stance(111);rig.s[3]=h.HIP150;rig.s[4]=-h.HIP150
        elif mode!='timeout':rig.s=h.stance(111)
        if mode not in ('timeout','asymmetric','change','cancel'):
            assert not lib.jump_phase(),mode
        assert rig.tick(510,H)==h.HOLD and not lib.jump_number() and not lib.jump_phase(),mode
    else:
        assert lib.jump_phase()==1
        if phase>=2:
            rig.s=h.stance(111)
            for _ in range(320):
                if lib.jump_phase()==2:break
                assert rig.one(H)==h.HOLD
            assert lib.jump_phase()==2 and lib.jump_number()==1,(mode,rig.status(),lib.jump_status())
            for i in [0,1,3,4]:
                if ramped:assert 4.5<abs(rig.out[i])<6.
                else:assert 17.98<abs(rig.out[i])<=18
        if phase>=3:
            rig.s=h.stance(170)
            rig.s[6]=rig.s[9]=-9.;rig.s[7]=rig.s[10]=9.
            assert rig.one(H)==h.HOLD and lib.jump_phase()==3
            rig.s=h.stance(120)
            for _ in range(260):
                if lib.jump_phase()==phase:break
                rig.one(H)
            assert lib.jump_phase()==phase
        if mode in faults:
            for _ in range(4):
                if rig.one(L if mode=='CH6' else H,faults[mode],int(mode=='stop'))==h.TRIPPED:break
            assert lib.read_state()==h.TRIPPED and not any(rig.out),(mode,phase,rig.status())
            rig.tick(100,L)
            assert lib.off_status()==63 and not lib.read_hot(),mode
        elif mode=='sag':
            assert rig.one(H,56)==h.HOLD and lib.jump_phase()!=2
            assert max(abs(x) for x in rig.out)<=5.2
        elif mode=='partial':
            rig.s=h.stance(130)
            rig.s[6]=rig.s[9]=-2.;rig.s[7]=rig.s[10]=2.
            n=1
            while lib.jump_phase()==2 and n<30:
                rig.one(H);n+=1
            assert n==27 and lib.jump_phase()!=2
        elif mode=='jam':
            if ramped:
                prev=abs(rig.out[0])
                for n in range(1,12):
                    assert rig.one(H)==h.HOLD and lib.jump_phase()==2
                    assert prev<=abs(rig.out[0])<=18.
                    prev=abs(rig.out[0])
                for i in [0,1,3,4]:assert 17.98<abs(rig.out[i])<=18
            assert rig.tick(1 if ramped else 8,H)==h.HOLD and lib.jump_phase()==5
            assert max(abs(x) for x in rig.out)<=5.2
        else:
            rig.s=h.stance(150)
            if mode=='cooldown':
                rig.tick(250,H)
                lib.rc_set(5,L);rig.tick(250,H);lib.rc_set(5,H)
            assert rig.tick(1700,H)==h.HOLD and not lib.jump_phase() and lib.jump_number()==1
            h.assert_caps(lib,rig.out)
            lib.rc_set(5,L);rig.tick(125,H);lib.rc_set(5,h.MID);rig.tick(20,H)
            lib.rc_set(5,H);rig.tick(20,H)
            assert lib.jump_phase()==1
            rig.s=h.stance(111);rig.tick(195,H)
            assert lib.jump_phase()==2 and lib.jump_number()==2
    if ramped and mode in ('sag','jam','partial'):
        rig.tick(600,L)
        tag={'sag':'POWER','jam':'SLOW','partial':'TIME'}[mode]
        firmware=(h.FULL_USER/'stand.c').read_text(encoding='utf-8')
        label=next(tag for tag in ('[R42_TAKEOFF]','[R41_TAKEOFF]','[R40_TAKEOFF]','[R39_TAKEOFF]','[R38_TAKEOFF]','[R37_TAKEOFF]','[R36_TAKEOFF]','[R35_TAKEOFF]','[R34_TAKEOFF]','[R33_TAKEOFF]','[R32_TAKEOFF]','[R31_TAKEOFF]','[R30_TAKEOFF]') if tag in firmware)
        assert any(label in line and 'cut='+tag in line for line in h.log_lines(lib)),(mode,h.log_lines(lib)[-4:])
    rig.check_host()
    return rig.status(),lib.jump_status().decode(),lib.jump_number()
if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('--src',type=Path,required=True)
    ap.add_argument('--csv',type=Path,required=True)
    args=ap.parse_args()
    h.FULL_USER=args.src.resolve()
    cases=[(s,0) for s in blocked]+[(s,phase) for s in faults for phase in range(1,6)]
    cases+=[(s,2) for s in ['jam','partial','sag']]+[('cooldown',5),('one_shot',5)]
    with tempfile.TemporaryDirectory() as td,args.csv.open('w',newline='') as f:
        dll=h.build_full(Path(td))
        w=csv.writer(f);w.writerow(['case','phase','state','why','launches'])
        for name,phase in cases:
            ctx=h.Context(Path(td),dll,None,None,None,None)
            try:w.writerow([name,phase,*check(ctx,name,phase)])
            finally:ctx.unload()
    print('PASS',len(cases),'jump checks')
