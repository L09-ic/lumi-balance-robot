"""R25 production state machine and MIT wire replay on a four-idler MuJoCo model.
Angles in CSV are degrees, distances metres, speed rad/s, and times ms except
settle (s) and end (2 ms ticks). The fixture seeds the calibrated attitude.
Only the test harness observes ground truth, not the self-righting controller.
"""
import sys,math as m
from pathlib import Path
import numpy as np
root=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(root/'04-工具/stand_test'),str(root/'04-工具/wheel_sim/contact')]
import plant, mujoco as mj
from verify_full_control import plant_sample
from collections import deque
def model(mu=.7,com=(0,0),c=.025):
    # Passive idlers on each end. Low rolling friction along the floor.
    xml=plant.model(mu=mu,com=com)
    wheels=''
    for x,y in [(.163,.07865),(-.164,.08065)]:
        for s in [-1,1]:
            wheels+=f'<geom type="sphere" pos="{x} {s*y} -.03956" size=".010" priority="1" friction="{c} .0001 .0001" contype="2" conaffinity="1"/>'
    return mj.MjModel.from_xml_string(xml.replace('<freejoint/>','<freejoint/>'+wheels))
def init(p,sign=1,l=.15,ang=0,settle=.8):
    d=mj.MjData(p)
    q=plant.inverse(l,ang*sign);a=.163 if sign>0 else .164
    def gap(v):return .058+l*m.cos(v+ang)-a*m.sin(v)-.03956*m.cos(v)
    lo,hi=0,1.35
    for _ in range(40):
        mid=(lo+hi)/2
        if gap(mid)>0:lo=mid
        else:hi=mid
    v=sign*lo
    d.qpos[:7]=[0,0,.068+l*m.cos(lo+ang),m.cos(v/2),0,m.sin(v/2),0]
    d.qpos[7:]=q[:2]+[0]+q[2:]+q+[0]
    mj.mj_forward(p,d)
    if settle:mj.mj_step(p,d,nstep=int(settle/.0005))
    return d
def fmt(d):
    a=plant_sample(d)
    return ' '.join('%6.1f'%m.degrees(a[k]) for k in [12,13,0,1,3,4])+'  '+ ' '.join('%5.2f'%a[k] for k in [15,6,7,8])+f' x={d.qpos[0]:.3f} z={d.qpos[2]:.3f}'

import verify_full_state as host
import tempfile,csv,argparse
from concurrent.futures import ProcessPoolExecutor
RISING=5

def run(task):
    dll,sign,l,drag,mu,com,settle,verbose=task
    p=model(mu=mu,com=(com,0)); d=init(p,sign,l,settle=settle)
    out=host.Vec();delay=deque([np.zeros(6),np.zeros(6)]);effort=np.zeros(6)
    previous=d.qvel[:3].copy();x0=d.qpos[0]
    caps=np.tile([plant.JOINT['output_limit_Nm']]*2+[plant.WHEEL_CAP],2)
    initial=plant.StopMonitor(p);rate=0.; tail=[]
    seq=[];roll=travel=omega=tip=0.;handoff=0;peak=0;stops=plant.StopMonitor(p)
    with tempfile.TemporaryDirectory(dir=dll.parent.parent) as td:
        ctx=host.Context(Path(td),dll,None,None,None,None)
        try:
            lib=ctx.fresh_full()
            lib.inject_acc.argtypes=[host.F]*3
            lib.seed_imu.argtypes=[host.F]*2
            lib.seed_imu(*plant_sample(d)[12:14])
            lib.estimated_pitch.restype=host.F
            lib.estimated_roll.restype=host.F
            for k in range(-150,2000):
                a=plant_sample(d)
                g=(d.qvel[:3]-previous)/.002;previous[:]=d.qvel[:3];g[2]+=9.81
                g=np.clip(d.xmat[1].reshape(3,3).T@g/9.81,-6,6)
                lib.inject_acc(*g)
                st=lib.run_tick(host.Sample(*a),out,host.HIGH if k>=0 else host.LOW,0,host.ERR)
                if lib.host_error_count():raise ValueError(lib.host_error_text())
                if not seq or st!=seq[-1]:seq.append(st)
                if k<0:
                    mj.mj_step(p,d,nstep=4)
                    continue
                rate=max(rate,abs(a[15]))
                if k>=1750:tail.append(float(d.qpos[0]))
                if st==host.HOLD and not handoff:handoff=k
                roll=max(roll,abs(a[13]));travel=max(travel,abs(d.qpos[0]-x0))
                tip=max(tip,-sign*a[12]);omega=max(omega,abs(a[8]),abs(a[11]))
                peak=max(peak,abs(out[2]),abs(out[5]))
                if verbose and (k%verbose==0 or st not in (host.HOLD,RISING)):
                    print(k,st,fmt(d),'acc',g.round(2),'est',round(m.degrees(lib.estimated_pitch()),2),'T',np.array(out[:3]).round(2))
                if st not in (host.HOLD,RISING,host.ENABLING):break
                delay.append(np.array(out))
                effort+=(1-m.exp(-.002/.006))*(delay.popleft()-effort)
                if drag:
                    for joint,ratio in (('LW',1.2 if effort[2]>0 else .70),('RW',1.0 if effort[5]>0 else 1.06)):
                        idx=p.joint(joint).dofadr[0]
                        p.dof_frictionloss[idx]=.09+(.28*ratio-.09)*m.exp(-(d.qvel[idx]/.24)**2)
                cap=plant.available_torque(caps,np.array(a[6:12]),effort)
                d.ctrl[:]=np.clip(effort,-cap,cap)/p.actuator_gear[:,0]
                for _ in range(4):
                    mj.mj_step(p,d)
                    if k<=105:initial.sample(d)
                    else:stops.sample(d)
            ok=(st==host.HOLD and RISING in seq and not lib.read_tolerant() and
                abs(a[12])<.07 and abs(a[13])<.07 and abs(d.qvel[0])<.10 and not stops.hits and rate<500*host.DEG and np.ptp(tail)<.020)
            return dict(side=sign,length=l,drag=drag,mu=mu,com=com,settle=settle,ok=int(ok),
                seq='-'.join(str(i) for i in seq),end=k,reason=lib.status_text().decode(),
                tol=lib.read_tolerant(),pitch=round(m.degrees(a[12]),2),roll=round(m.degrees(roll),2),
                opposite=round(m.degrees(tip),2),travel=round(travel,3),wheel=round(omega,1),
                peak=round(peak,3),tail_mm=round(np.ptp(tail)*1000,2) if tail else None,
                pitch_rate=round(m.degrees(rate),2),first210ms=initial.ms,stops=stops.ms,hold_ms=2*handoff)
        finally:ctx.unload()

def check_interlocks(dll,r26=False):
    r27='rise.waiting' in (host.FULL_USER/'self_right.h').read_text()
    from contextlib import contextmanager
    @contextmanager
    def rig():
        with tempfile.TemporaryDirectory(dir=dll.parent.parent) as td:
            ctx=host.Context(Path(td),dll,None,None,None,None)
            try:
                yield host.Rig(ctx.fresh_full())
            finally:ctx.unload()
    def set_down(b,sign):
        b.s=host.Sample(*plant_sample(init(p,sign,.106,settle=1.2)))
        b.lib.inject_acc.argtypes=[host.F]*3
        b.lib.inject_acc(-m.sin(b.s[12]),0,m.cos(b.s[12]))
    def entered(b,s):
        set_down(b,s)
        assert b.tick(175)==host.READY and 'READY' in b.status(),b.status()
        assert b.one(host.HIGH)==host.ENABLING,b.status()
        assert b.one(host.HIGH)==RISING,b.status()
    def off(b,normal=False):
        assert b.lib.read_disabled_count()>=6 and b.lib.read_expected_off()==63,b.status()
        assert not any(b.out)
        b.tick(100,host.HIGH)
        assert b.lib.off_status()==63 and b.lib.read_hot()==0,b.status()
        assert b.lib.read_state()==(host.MONITOR if normal else host.TRIPPED) and not b.lib.read_soft_trip(),b.status()
        b.check_host()
    p=model()
    for s in (1,-1):
        for length in (.106,.15,.20):
            with rig() as b:
                host.arm(b)
                b.s=host.Sample(*plant_sample(init(p,s,length,settle=0)))
                if r26:
                    assert b.tick(39,host.HIGH)==host.HOLD,b.status()
                    b.s[15]=-s*.5
                    assert b.tick(60,host.HIGH)==host.HOLD,b.status()
                    b.s[15]=0.
                    assert b.tick(39,host.HIGH)==host.HOLD,b.status()
                    b.s[12]-=s*1.5*host.DEG
                    assert b.tick(45,host.HIGH)==host.HOLD,b.status()
                    b.s[12]+=s*1.5*host.DEG
                    assert b.tick(39,host.HIGH)==host.HOLD,b.status()
                assert b.tick(1 if r26 else 3,host.HIGH)==host.TRIPPED,b.status()
                assert b.status()==('FALL_FRONT' if s>0 else 'FALL_REAR')
                off(b)
                assert b.lib.enabled_hips()==4 and b.lib.enabled_hubs()==2
                entered(b,s)
                assert b.lib.enabled_hips()==8 and b.lib.enabled_hubs()==4
                assert b.one(host.LOW)==host.TRIPPED
                b.check_host()
            print('PASS fall, OFF, re-arm',s,length)
        with rig() as b:
            host.arm(b)
            b.s=host.stance(200)
            b.s[12]=s*40*host.DEG
            assert b.tick(8,host.HIGH)==host.HOLD,b.status()
            b.s[12]=s*59*host.DEG;b.s[13]=10*host.DEG
            assert b.tick(6,host.HIGH)==host.HOLD,b.status()
            b.check_host()
        print('PASS long legs / single side',s)
        for name in ('high_boot','lost','short_low','stick','motion','side','ack','stuck','low','stall','timeout',
                     'middle','radio','failsafe','gyro','can','tx','late','kill','hip','spin','cancel','no_off'):
            with rig() as b:
                if name in ('high_boot','lost','short_low','stick','motion','side','ack'):
                    set_down(b,s)
                    if name=='stick':b.lib.rc_set(2,1500)
                    if name=='motion':b.s[15]=1.
                    if name=='side':b.s[13]=.25
                    if name!='high_boot':b.tick(175 if name!='short_low' else 20)
                    if name=='lost':b.one(host.LOW,46)
                    if name=='ack':
                        assert b.one(host.HIGH)==host.ENABLING
                        b.tick(20,host.HIGH,34)
                        off(b)
                    else:
                        b.tick(100,host.HIGH)
                        # No delayed start if the operator restores neutral.
                        b.lib.rc_set(2,992)
                        b.s=host.stance()
                        b.tick(100,host.HIGH)
                        assert not b.lib.enabled_hips() and not b.lib.enabled_hubs(),name
                else:
                    entered(b,s)
                    if name in ('stall','timeout'):
                        # Immobilise the chassis, then either keep it tilted
                        # or leave the wheels spinning after apparent lift.
                        b.tick(150,host.HIGH)
                        b.s=host.stance(155 if r26 else 130)
                        if r27:
                            # Fixture follows the alignment target then jams at launch.
                            b.s=host.Sample(*plant_sample(init(p,s,.166,settle=0)))
                            b.lib.seed_imu.argtypes=[host.F]*2
                            b.lib.seed_imu(b.s[12],0.)
                            b.lib.inject_acc(-m.sin(b.s[12]),0.,m.cos(b.s[12]))
                        if name=='stall':
                            b.tick(300,host.HIGH)
                            assert b.status()=='RISE_STALL',b.status()
                        else:
                            b.tick(100,host.HIGH)
                            b.lib.seed_imu.argtypes=[host.F]*2
                            b.lib.seed_imu(0.,0.)
                            b.lib.inject_acc(0.,0.,1.)
                            b.s[8]=b.s[11]=4.
                            b.tick(1060,host.HIGH)
                            assert b.status()=='RISE_TIMEOUT',b.status()
                    elif name=='stuck':
                        b.tick(220,host.HIGH)
                        assert b.status() in ('RISE_TRAVEL','RISE_FOLD'),b.status()
                    else:
                        if name=='spin': b.s[8]=40.
                        if name=='hip': b.s[0]=.20
                        if name=='cancel':b.lib.rc_set(4,1500)
                        sw={'low':host.LOW,'middle':host.MID}.get(name,host.HIGH)
                        err={'radio':46,'failsafe':3,'gyro':5,'can':4,'tx':55,'late':52}.get(name,host.ERR)
                        assert b.one(sw,err,int(name in ('kill','no_off')))==host.TRIPPED,(name,b.status())
                    if name=='no_off':
                        b.tick(70,host.HIGH,29)
                        assert b.lib.read_latched() and b.status()=='OFF_MISSING'
                    else:off(b,name=="low")
                b.check_host()
            print('PASS',s,name)
def fall_cycle(dll,sign,length,drag,r26=False):
    """Move a restrained fixture to roller contact, then release the joints
    with CH6 still high. Run the entire passive/low/high recovery on one DLL.
    This measures control logic, not impact loads during an uncontrolled fall.
    """
    p=model()
    d=init(p,sign,length,settle=0)
    resting=plant_sample(d)
    end_pitch=resting[12]
    with tempfile.TemporaryDirectory(dir=dll.parent.parent) as tmp:
        ctx=host.Context(Path(tmp),dll,None,None,None,None)
        try:
            lib=ctx.fresh_full()
            lib.seed_imu.argtypes=[host.F]*2
            lib.inject_acc.argtypes=[host.F]*3
            lib.estimated_pitch.restype=host.F
            lib.seed_imu(0.,0.)
            lib.inject_acc(0.,0.,1.)
            rig=host.Rig(lib)
            host.arm(rig)
            # Hold the selected height and rotate the fixture over 600 ms.
            for k in range(1,371 if r26 else 311):
                a=resting.copy()
                frac=min(1.,k/300.)
                a[12]=end_pitch*(.5-.5*m.cos(m.pi*frac))
                a[15]=end_pitch*m.pi/1.2*m.sin(m.pi*frac)
                lib.inject_acc(-m.sin(a[12]),0.,m.cos(a[12]))
                rig.s=host.Sample(*a)
                state=rig.one(host.HIGH)
                if state==host.TRIPPED:break
            assert state==host.TRIPPED and rig.status()==('FALL_FRONT' if sign>0 else 'FALL_REAR'),rig.status()
            detected=m.degrees(a[12]); trip=rig.status()
            assert abs(detected-m.degrees(end_pitch))<3 and not any(rig.out)
            prev=d.qvel[:3].copy()
            delay=deque([np.zeros(6),np.zeros(6)])
            effort=np.zeros(6)
            caps=np.tile([plant.JOINT['output_limit_Nm']]*2+[plant.WHEEL_CAP],2)
            hold_ms=None
            for k in range(-800,2000):
                a=plant_sample(d)
                acc=(d.qvel[:3]-prev)/plant.DT
                prev[:]=d.qvel[:3];acc[2]+=9.81
                g=np.clip(d.xmat[1].reshape(3,3).T@acc/9.81,-6,6)
                lib.inject_acc(*g)
                rig.s=host.Sample(*a)
                state=rig.one(host.LOW if -200<=k<0 else host.HIGH)
                if k< -200:
                    assert state==host.TRIPPED and not any(rig.out) and lib.enabled_hips()==4
                    if k==-201:assert lib.off_status()==63 and lib.read_hot()==0
                elif k<0:
                    assert state in (host.TRIPPED,host.MONITOR,host.READY) and not any(rig.out)
                    if k==-1:assert 'READY' in rig.status(),rig.status()
                elif k==0:assert state==host.ENABLING,rig.status()
                else:
                    assert state in (RISING,host.HOLD), (k,rig.status())
                    if state==host.HOLD and not hold_ms:hold_ms=k*2
                delay.append(np.array(rig.out))
                effort+=(1-m.exp(-.002/.006))*(delay.popleft()-effort)
                if drag:
                    for joint,ratio in (('LW',1.2 if effort[2]>0 else .70),('RW',1.0 if effort[5]>0 else 1.06)):
                        idx=p.joint(joint).dofadr[0]
                        p.dof_frictionloss[idx]=.09+(.28*ratio-.09)*m.exp(-(d.qvel[idx]/.24)**2)
                cap=plant.available_torque(caps,np.array(a[6:12]),effort)
                d.ctrl[:]=np.clip(effort,-cap,cap)/p.actuator_gear[:,0]
                mj.mj_step(p,d,nstep=4)
            rig.check_host()
            assert state==host.HOLD and hold_ms and not lib.read_tolerant()
            assert abs(a[12])<.07 and abs(a[13])<.07 and abs(d.qvel[0])<.10
            print('PASS cycle',trip,length,drag,round(detected,2),round(m.degrees(end_pitch),2),hold_ms)
        finally:ctx.unload()

def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--out',type=Path,required=True)
    ap.add_argument('--src',type=Path,default=host.FULL_USER)
    ap.add_argument('--workers',type=int,default=8)
    ap.add_argument('--guards',action='store_true')
    args=ap.parse_args()
    folder=args.out.resolve();folder.mkdir(parents=True,exist_ok=False)
    host.FULL_USER=args.src.resolve()
    dll=host.build_full(folder)
    r26="FALL_CONFIRM_TICKS" in (host.FULL_USER/"stand.h").read_text()
    check_interlocks(dll,r26)
    for sign in (1,-1):
        for length in (.106,.15,.2):
            for drag in (0,1):
                fall_cycle(dll,sign,length,drag,r26)
    if args.guards:return
    cases=[(dll,s,l,d,mu,x,1.2,0) for s in [-1,1] for l in [.106,.12,.15,.18,.20] for d in [0,1] for mu in [.5,.7,.9] for x in [0,-.005,.005]]
    with ProcessPoolExecutor(args.workers) as pool,(folder/'summary.csv').open('w',newline='') as f:
        passed=0
        for i,row in enumerate(pool.map(run,cases)):
            if not i:
                w=csv.DictWriter(f,fieldnames=list(row));w.writeheader()
            w.writerow(row);f.flush()
            passed+=row['ok']
    print('Passed',passed,'of',len(cases))
    assert passed==len(cases)

if __name__=='__main__':main()
