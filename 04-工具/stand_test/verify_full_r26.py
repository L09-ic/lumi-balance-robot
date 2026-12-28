"""R26 extended state machine and MIT wire replay on a four-idler MuJoCo model.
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
from verify_full_r25 import model,init,fmt
import verify_full_state as host
import tempfile,csv,argparse
from concurrent.futures import ProcessPoolExecutor
RISING=5

def run(task):
    dll,sign,l,drag,mu,com,settle,verbose,profile,*fixture=task
    # Optional R32 replay of residual forward drive near upright.
    # Wheel effort still goes through the same speed and torque bounds.
    noise=''
    low_ticks=150
    horizon=2000
    qerr=None
    roll_error=0.
    if len(fixture)==4 and isinstance(fixture[-1],dict):
        low_ticks=fixture[-1].get('low_ticks',150)
        horizon=fixture[-1].get('horizon',2000)
        qerr=fixture[-1].get('qerr')
        noise=fixture[-1].get('noise','')
        roll_error=m.radians(fixture[-1].get('roll_error',0.))
        fixture=fixture[:-1]
    surge=0.
    if len(fixture)==1 and isinstance(fixture[0],dict):
        surge=fixture[0]['surge']
        fixture=[]
    friction,hip_loss,damping,gain,lag,inertia=profiles[profile]
    p=model(mu=mu,com=(com,0),c=friction)
    for name in plant.HIP_NAMES:
        j=p.joint(name).dofadr[0]
        p.dof_frictionloss[j]=hip_loss
        p.dof_damping[j]+=damping
    p.body_inertia[p.body('chassis').id]*=inertia
    mj.mj_setConst(p,mj.MjData(p))
    d=init(p,sign,l,ang=fixture[0] if fixture else 0,settle=settle)
    if len(fixture)==3:
        # At zero roll the two idlers define the ground line. The
        # lower of the two tires fixes pitch. The other may be clear.
        right=init(p,sign,fixture[1],ang=fixture[2],settle=0)
        if abs(right.qpos[5])>abs(d.qpos[5]):
            d.qpos[:7]=right.qpos[:7]
        d.qpos[12:]=right.qpos[12:]
        mj.mj_forward(p,d)
        z=[d.geom(i+'tire').xpos[2]-.068 for i in 'LR']
        assert abs(min(z))<1.e-6 and max(z)<.18,z
    if noise.startswith('bank'):
        # Hold the initial pose at first floor contact and release at ACK.
        half=m.radians(float(noise[4:]))/2
        cp,sp=d.qpos[3],d.qpos[5]
        cr,sr=m.cos(half),m.sin(half)
        d.qpos[3:7]=[cp*cr,cp*sr,sp*cr,-sp*sr]
        mj.mj_forward(p,d)
        d.qpos[2]-=min([d.geom(i+'tire').xpos[2]-.068 for i in 'LR']+
                       [d.geom_xpos[i,2]-.010 for i in (1,2,3,4)])
        mj.mj_forward(p,d)
    upright_ms=None; near_rate=0.; near_speed=0.
    gapmax=0.;first_lift=None;pre_pitch=0;rollout=0.
    blue=False; low_reason=""
    rollers=(1,2) if sign>0 else (3,4)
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
            if noise=='smallStick':lib.rc_reset()
            lib.seed_imu(plant_sample(d)[12],plant_sample(d)[13]+roll_error)
            lib.estimated_pitch.restype=host.F
            lib.estimated_roll.restype=host.F
            for k in range(-low_ticks,horizon):
                a=plant_sample(d)
                g=(d.qvel[:3]-previous)/.002;previous[:]=d.qvel[:3];g[2]+=9.81
                g=np.clip(d.xmat[1].reshape(3,3).T@g/9.81,-6,6)
                # Passive readings only. No change to the plant once motors are on.
                if noise and k<0 and k%25==5:
                    a=list(a)
                    if noise=='gyro':a[15]+=.25
                    if noise=='wheel':a[8]=2.35
                    if noise=='hip':a[6]=.51
                    if noise=='gravity':g[2]+=.105
                if k<0 and noise:
                    a=list(a)
                    if noise=='briefHip' and k%33==7:a[6]=.58
                    if noise=='bothHip' and k%33==7:a[6]=a[9]=.50
                    if noise=='briefRate' and k%30 in (5,6):a[15]+=.25
                    if noise=='briefZ' and k%30 in (5,6):g[2]+=.105
                    if noise=='smallStick':lib.rc_set(4,1055 if k%29<5 else 992)
                if noise.startswith('slope') and k<=1:
                    # Passive attitude/gravity offset, held only through ACK.
                    bias=m.radians(float(noise[5:]))
                    g=np.array([-m.sin(a[12]+bias),0.,m.cos(a[12]+bias)])
                if noise in ('positive','negative') and k<=1:
                    # Static inclination of the gravity estimate while waiting.
                    bias=(1 if noise=='positive' else -1)*sign*m.radians(7.6)
                    g=np.array([-m.sin(a[12]+bias),0.,m.cos(a[12]+bias)])
                lib.inject_acc(*g)
                # R38 optional encoder offset. Only modify firmware input,
                # never plant state, stop monitoring or the scoring signals.
                feedback=a
                if qerr:
                    feedback=list(a)
                    for joint,err in zip((0,1,3,4),qerr):
                        scale=1.
                        if noise=='relax':
                            scale=max(0.,min(1.,(m.radians(31.)-abs(a[joint]))/m.radians(4.)))
                        if err and noise in ('edgeQ','edgeEach') and k<=1:
                            shift=joint*5 if noise=='edgeEach' else 0
                            err+=.2 if ((k+shift)//6)%2 else -.2
                        feedback[joint]+=m.copysign(1.,a[joint])*m.radians(err)*scale
                # R41 optional deterministic input jitter, including a single
                # repeated velocity sample. Ground truth is never overwritten.
                if noise.startswith('drive') and k>=0:
                    phase=int(noise[5:])
                    feedback=list(feedback)
                    feedback[15]+=.036*m.sin(.51*k+phase)
                    for j in (8,11):
                        feedback[j]+=.28*m.sin(.37*k+phase+j)
                    if k and (k+phase)%13==0:
                        for j in (8,11):
                            feedback[j]=previous_speed[j]
                    previous_speed={j:feedback[j] for j in (8,11)}
                st=lib.run_tick(host.Sample(*feedback),out,host.HIGH if k>=0 else host.LOW,0,0 if noise and k<0 else host.ERR)
                if k==-1 and noise:
                    blue=lib.led_color()==host.BLUE
                    low_reason=lib.status_text().decode()
                if lib.host_error_count():raise ValueError(lib.host_error_text())
                if k>200 and abs(a[12])<5*host.DEG and st==RISING:
                    if upright_ms is None:upright_ms=k*2
                    near_rate=max(near_rate,abs(a[15]))
                    near_speed=max(near_speed,abs(d.qvel[0]))
                if not seq or st!=seq[-1]:seq.append(st)
                if k==0:pre_pitch=m.degrees(a[12])
                if k<0 or (fixture and k==0 and st==host.ENABLING):
                    if not fixture:mj.mj_step(p,d,nstep=4)
                    continue
                clearance=min(d.geom_xpos[i,2] for i in rollers)-.010
                gapmax=max(gapmax,clearance)
                if clearance>.01 and first_lift is None:first_lift=k*2
                if not handoff:rollout+=.002*.068*abs((a[8]+a[11])*.5)
                rate=max(rate,abs(a[15]))
                if k>=horizon-250:tail.append(float(d.qpos[0]))
                if st==host.HOLD and not handoff:handoff=k
                roll=max(roll,abs(a[13]));travel=max(travel,abs(d.qpos[0]-x0))
                tip=max(tip,-sign*a[12]);omega=max(omega,abs(a[8]),abs(a[11]))
                peak=max(peak,abs(out[2]),abs(out[5]))
                if verbose and (k%verbose==0 or st not in (host.HOLD,RISING)):
                    print(k,st,fmt(d),'acc',g.round(2),'est',round(m.degrees(lib.estimated_pitch()),2),'T',np.array(out[:3]).round(2))
                if st not in (host.HOLD,RISING,host.ENABLING):break
                delay.append(np.array(out)*np.array([1,1,gain,1,1,gain]))
                effort+=(1-m.exp(-.002/lag))*(delay.popleft()-effort)
                if drag:
                    for joint,ratio in (('LW',1.2 if effort[2]>0 else .70),('RW',1.0 if effort[5]>0 else 1.06)):
                        idx=p.joint(joint).dofadr[0]
                        p.dof_frictionloss[idx]=.09+(.28*ratio-.09)*m.exp(-(d.qvel[idx]/.24)**2)
                demand=effort
                if surge and upright_ms is not None and 0<=k*2-upright_ms<80:
                    demand=effort.copy()
                    demand[[2,5]]+=surge
                cap=plant.available_torque(caps,np.array(a[6:12]),demand)
                d.ctrl[:]=np.clip(demand,-cap,cap)/p.actuator_gear[:,0]
                for _ in range(4):
                    mj.mj_step(p,d)
                    if k<=105:initial.sample(d)
                    else:stops.sample(d)
            ok=(st==host.HOLD and RISING in seq and not lib.read_tolerant() and
                abs(a[12])<.07 and abs(a[13])<.07 and abs(d.qvel[0])<.10 and not stops.hits and rate<500*host.DEG and len(tail)==250 and np.ptp(tail)<.020)
            gate=dict(blue=int(blue),low_reason=low_reason) if noise else {}
            return dict(**gate,surge=surge,version=dll.parent.parent.name,profile=profile,side=sign,length=l,drag=drag,mu=mu,com=com,settle=settle,ok=int(ok),
                fixture_deg=round(m.degrees(fixture[0]),1) if fixture else '',initial_deg=round(pre_pitch,2),lift_ms=first_lift,clearance=round(gapmax*1000,1),spin=round(rollout,3),
                seq='-'.join(str(i) for i in seq),end=k,reason=lib.status_text().decode(),
                tol=lib.read_tolerant(),pitch=round(m.degrees(a[12]),2),roll=round(m.degrees(roll),2),
                opposite=round(m.degrees(tip),2),travel=round(travel,3),wheel=round(omega,1),
                peak=round(peak,3),tail_mm=round(np.ptp(tail)*1000,2) if tail else None,
                pitch_rate=round(m.degrees(rate),2),first210ms=initial.ms,stops=stops.ms,hold_ms=2*handoff,
                upright_ms=upright_ms,near_rate=round(near_rate,3),near_speed=round(near_speed,3),
                end_wheel=round((a[8]+a[11])*.5,3),end_wy=round(a[15],3))
        finally:ctx.unload()

# Passive roller friction, hip friction/damping, wheel torque response,
# torque time constant and trunk inertia scale. Sensitivity scenarios only.
profiles={
 'base':(.025,0,0,1.,.006,1.),
 'floor':(.08,.10,.015,.90,.006,1.1),
 'stiff':(.16,.25,.04,.85,.008,1.3),
 'wheel':(.05,.08,.02,.68,.008,1.),
 'hip':(.04,.42,.05,.9,.006,1.),
 'drag':(.30,.15,.01,.85,.006,1.),
 'lag':(.04,.1,.015,1.,.011,1.25),
 'load':(.06,.22,.025,.85,.008,1.6)}
def check_recovery(dll):
    """Replay neutral-stick disturbances independently of the rigid-body tests."""
    for sign in (-1,1):
        for fault in ('bump','prolonged','stale','pitch','roll','repeat','swap'):
            with tempfile.TemporaryDirectory(dir=dll.parent.parent) as td:
                ctx=host.Context(Path(td),dll,None,None,None,None)
                try:
                    lib=ctx.fresh_full()
                    b=host.Rig(lib)
                    host.arm(b)
                    b.s=host.stance(150)
                    b.s[12]=sign*30*host.DEG
                    if fault in ('bump','prolonged','stale'):
                        lib.seed_imu.argtypes=[host.F]*2
                        lib.inject_acc.argtypes=[host.F]*3
                        lib.seed_imu(b.s[12],0.)
                        lib.inject_acc(0.,0.,0.)
                        if fault=='stale':
                            assert b.one(host.HIGH,5)==host.TRIPPED
                        else:
                            assert b.tick(16,host.HIGH)==host.HOLD,b.status()
                            if fault=='bump':
                                lib.inject_acc(-m.sin(b.s[12]),0.,m.cos(b.s[12]))
                                assert b.tick(40,host.HIGH)==host.HOLD,b.status()
                            else:
                                assert b.one(host.HIGH)==host.TRIPPED,b.status()
                        if fault!='bump':assert b.status()=='IMU',b.status()
                    elif fault in ('pitch','roll'):
                        b.s[12 if fault=='pitch' else 13]=sign*(66 if fault=='pitch' else 56)*host.DEG
                        assert b.one(host.HIGH)==host.TRIPPED and b.status()=='FALL_TIP'
                    else:
                        p=model()
                        for i in range(4):
                            side=-sign if fault=='swap' and i%2 else sign
                            b.s=host.Sample(*plant_sample(init(p,side,.15,settle=0)))
                            assert b.tick(39,host.HIGH)==host.HOLD,b.status()
                            if fault=='repeat':
                                b.s=host.stance(150)
                                assert b.one(host.HIGH)==host.HOLD
                        assert b.lib.read_disabled_count()==0
                    if fault not in ('bump','repeat','swap'):
                        assert not any(b.out) and lib.read_expected_off()==63
                        assert b.tick(100,host.HIGH)==host.TRIPPED
                        assert lib.off_status()==63 and lib.read_hot()==0
                    b.check_host()
                    print('PASS',sign,fault)
                finally:ctx.unload()


def main():
 ap=argparse.ArgumentParser()
 ap.add_argument('--out',type=Path,required=True)
 ap.add_argument('--src',type=Path,nargs='+',required=True)
 ap.add_argument('--workers',type=int,default=10)
 ap.add_argument('--mu',type=float,nargs='+',default=[.7,.5,.35,.3,.25,.18])
 ap.add_argument('--sign',type=int,nargs='+',default=[1,-1])
 ap.add_argument('--profile',nargs='+',default=list(profiles))
 ap.add_argument('--length',type=float,nargs='+',default=[.106,.15])
 args=ap.parse_args()
 folder=args.out.resolve();folder.mkdir(parents=True,exist_ok=False)
 cases=[]
 for src in args.src:
    host.FULL_USER=src.resolve()
    dll=host.build_full(folder/src.name)
    if "FALL_CONFIRM_TICKS" in (src/"stand.h").read_text():
        check_recovery(dll)
    cases.extend((dll,s,l,1,mu,0.,1.2,0,p) for p in args.profile for s in args.sign for l in args.length for mu in args.mu)
 with ProcessPoolExecutor(args.workers) as pool,(folder/'summary.csv').open('w',newline='') as f:
    for i,row in enumerate(pool.map(run,cases)):
        if not i:
            w=csv.DictWriter(f,fieldnames=list(row));w.writeheader()
        w.writerow(row);f.flush()
 print('Completed',len(cases))
if __name__=='__main__':main()
