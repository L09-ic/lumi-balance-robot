"""R29 CH5 -> firmware/IMU/MIT -> 6-shaft contact model. Offline only."""
from pathlib import Path
import csv, argparse, tempfile, ctypes as ct, math
from collections import deque
from concurrent.futures import ProcessPoolExecutor
import numpy as np
import verify_full_terrain as sim
from leap import launch_limits
host, plant, mj=sim.host, sim.plant, sim.mj
hips=[0,1,3,4]
def simulate(lib,speed=0.,drag=0,mu=.7,lag=4,tau=6,available=18.,skew=0.,com=0.,curve='rated',trace=None,release=None,
             moment=0.,fore=0.,slow=0,notch=0,impulse=0.,impulse_ms=0,perturb="",at=0,height=None,runup=None,measure=False):
    p=mj.MjModel.from_xml_string(plant.model(mu=mu,com=(com,0.)))
    # Extra scenarios use the same controller, IMU, wire format and pass criteria.
    pulse_ticks=0
    push_at=None
    for i in hips:p.actuator_ctrlrange[i]=[-1.8,1.8]
    if drag:
        for name in ("LA","LE","LW","RA","RE","RW"):
            idx=p.joint(name).dofadr[0]
            p.dof_frictionloss[idx]=.28 if name.endswith("W") else .15
            p.dof_solref[idx,0]=.002
            p.dof_solimp[idx,:2]=.999
    d=mj.MjData(p)
    d.qpos[:]=plant.start(length=.150)[1].qpos
    mj.mj_forward(p,d)
    tires=[p.geom(side+"tire").id for side in "LR"]
    stops=plant.StopMonitor(p)
    s=host.Sample(*sim.plant_sample(d))
    out=host.Vec()
    lib.jump_status.restype=ct.c_char_p
    lib.inject_acc.argtypes=[host.F]*3
    lib.rc_reset()
    lib.rc_set(5,192)
    for _ in range(150):state=lib.run_tick(s,out,host.LOW,0,host.ERR)
    assert state==host.READY
    assert lib.run_tick(s,out,host.HIGH,0,host.ERR)==host.ENABLING
    delay=deque([np.zeros(6) for _ in range(lag//2)])
    effort=np.zeros(6)
    base=np.array([5.2,5.2,plant.WHEEL_CAP]*2)
    prev=d.qvel[:3].copy()
    trigger=int(500*(1.3+abs(speed)*2.5))
    if height is not None:
        # Move CH3 on the actual remote path before the requested jump.
        trigger+=760
        height_ticks=round(abs(height-150)/.14)
    if runup is not None:
        trigger=(300 if height is None else 940)+round(runup*500)
    # Rolling trials include a separate window for acceleration or braking.
    # Preserve all original fixed-horizon tests when measure is off.
    window=3000 if measure and (runup is not None or release is not None) else 1300
    end=trigger+window
    rows=[]
    for k in range(end):
        if height is not None and height_ticks:
            if k==220:lib.rc_set(3,1811 if height>150 else 172)
            if k==220+height_ticks:lib.rc_set(3,992)
        if k==(300 if height is None else 940) and speed:lib.rc_set(2,992+int(np.sign(speed))*(60+round(abs(speed)*253)))
        if k==trigger:lib.rc_set(5,1792)
        if perturb=='brake35' and k==trigger:lib.rc_set(2,992)
        if perturb=='reverse35' and k==trigger:lib.rc_set(2,992-int(np.sign(speed))*300)
        if perturb=='cancel35' and k==trigger+110:lib.rc_set(2,992)
        if perturb=='turn35' and k==trigger:lib.rc_set(4,1230)
        if perturb=='turn35' and k==trigger+60:lib.rc_set(4,992)
        if perturb=='high35' and k==trigger+80:lib.rc_set(2,992+int(np.sign(speed))*360)
        if release is not None and k==trigger+release//2:lib.rc_set(2,992)
        if perturb=='trim35' and k in (trigger+105,trigger+165):
            lib.rc_set(2,992+int(np.sign(speed))*(60+round(abs(speed)*253)+(16 if k==trigger+105 else -8)))
        a=sim.plant_sample(d)
        acc=(d.qvel[:3]-prev)/.002
        prev[:]=d.qvel[:3]
        acc[2]+=9.81
        g=np.clip(d.xmat[1].reshape(3,3).T@acc/9.81,-6.,6.)
        # R33: keep plant velocity separate from an injected sensor error.
        shaft_velocity=a[6:12]
        if perturb.startswith('rate') and k-trigger==at//2 and lib.jump_phase()==1:
            a=list(a)
            a[15 if perturb=='rateP' else 14]+=.72
        if perturb=='bounce' and k-trigger in (at//2,at//2+10) and lib.jump_phase()==1:
            g[2]+=1.02
        if perturb=='rpm' and k-trigger in (at//2,at//2+1) and lib.jump_phase()==1:
            a=list(a)
            a[8]+=7.4
            a[11]+=7.4
        # A two millisecond velocity excursion relative to encoder travel.
        if perturb=='hip_rate' and push_at is not None and k-push_at==at//2 and lib.jump_phase()==2:
            a=list(a)
            a[6]-=5.5
            a[7]+=5.5
        # R32: measured inputs only, not a change to the plant or scoring.
        # Inject short sensor deviations before launch, never during thrust.
        age=(k-trigger)*2-at
        prep=perturb and age>=0 and lib.jump_phase()==1
        if prep:
            if perturb=='trim42' and age in (40,150):
                lib.rc_set(2,992+int(np.sign(speed))*(60+round(abs(speed)*253)+(45 if age==40 else 0)))
            if perturb=='chassis42' and age%32 in (0,2):
                a=list(a);a[15]+=.52 if age%32==0 else -.52
            if perturb=='buzz42' and age%20 in (0,2):g[2]+=.53 if age%20==0 else -.53
            if perturb=='burst42' and 110<=age<124:
                a=list(a);a[15]+=.63
            if perturb=='body42' and age%32==0:
                a=list(a);a[15]+=.46;g[2]+=.40
            if perturb=='pitch42' and 260<=age<276:g[2]+=.92
            if perturb=='motor42' and age%30 in (0,2):
                a=list(a)
                for j in (6,9):a[j]+=1.45;a[j+1]-=1.45
            if perturb in ('rc42','mix42'):
                step=(0,12,24,37,18,0,-14,-23,-9)[(age//52)%9]
                lib.rc_set(2,992+int(np.sign(speed))*(60+round(abs(speed)*253)+step))
            if perturb=='mix42' and age%24==0:g[2]+=.32
            if perturb=='shake42':g[2]+=.65
            if perturb=='yaw42':lib.rc_set(4,1190)
            if perturb=='later42' and age>=290:lib.rc_set(5,192)
            if perturb=='skew42':
                a=list(a);a[15]+=.67
            if perturb=='ripple36' and age%26==0:g[2]+=.30
            if perturb=='gyro36' and age%28==0:
                a=list(a);a[15]+=.44
            if perturb=='wheel36' and age%34==0:
                a=list(a);a[8]+=8.;a[11]+=8.
            if perturb=='rc36' and age%100 in (0,12):
                lib.rc_set(2,992+60+round(speed*253)+(12 if age%100==0 else 0))
            if perturb=='stick36' and age%96 in (0,12):lib.rc_set(3,1055 if age%96==0 else 992)
            if perturb=='hip36' and age%30==0:
                a=list(a)
                for j in (6,9):a[j]+=1.25;a[j+1]-=1.25
            if perturb=='ripple34' and age%16==0:g[2]+=.30
            if perturb=='shock34' and age%24==0:g[2]+=.43
            if perturb=='sticks34' and age<24:lib.rc_set(4,1055)
            if perturb=='sticks34' and age==24:lib.rc_set(4,992)
            if perturb=='gyro34' and age%26==0:
                a=list(a);a[15]+=.36
            if perturb=='skew34' and age%28==0:
                a=list(a);a[6]+=.85;a[7]-=.85
            if perturb=='vibe' and age%30==0: g[2]+=.31
            if perturb=='ripple' and age%32==0:
                a=list(a)
                for i in (6,7,9,10): a[i]+=(1 if i in (6,9) else -1)*.45
            if perturb=='bump' and age==0: g[2]+=1.05
            if perturb=='sample' and age==0: g[2]+=1.65
            if perturb=='offset' and age%28==0: g[2]-=.33
            if perturb=='settle' and age<210: g[2]+=.29
        lib.inject_acc(*(g if k>=100 else [0.,0.,1.]))
        if lib.jump_phase()==2:pulse_ticks+=1
        # Inject one battery dip using the existing 20.5 V host fixture.
        err=56 if notch and pulse_ticks==notch and lib.jump_phase()==2 else host.ERR
        if prep and age<4 and perturb in ('hip','wheel'):
            err=1 if perturb=='hip' else 8
        if prep and perturb=='feedback34' and age%34<4:err=1
        state=lib.run_tick(host.Sample(*a),out,host.HIGH,0,err)
        assert not lib.host_error_count(),lib.host_error_text()
        if state!=host.HOLD:break
        if push_at is None and lib.jump_phase()==2:push_at=k
        delay.append(np.array(out))
        effort+=(1-math.exp(-2/tau))*(delay.popleft()-effort)
        if drag:
            for name, ratio in (("LW",1.2 if effort[2]>0 else .70),("RW",1. if effort[5]>0 else 1.06)):
                idx=p.joint(name).dofadr[0]
                p.dof_frictionloss[idx]=.09+(.28*ratio-.09)*math.exp(-(d.qvel[idx]/.24)**2)
        omega=np.array(shaft_velocity if perturb=="hip_rate" else a[6:12])
        cap=launch_limits(base,omega,effort,available)
        if curve=='strong':
            cap=plant.available_torque(np.array([available,available,plant.WHEEL_CAP]*2),omega,effort)
        applied=np.clip(effort,-cap,cap)
        applied[:2]*=1-skew
        # Mismatch between front and rear branches during high drive.
        if max(abs(effort[hips]))>3:
            applied[[0,3]]*=1-fore
            applied[[1,4]]*=1+fore
        if slow and push_at is not None and k-push_at<slow//2:
            applied[hips]=np.clip(applied[hips],-1.1,1.1)
        d.xfrc_applied[1,4]=moment if 0<pulse_ticks<=10 and lib.jump_phase()==2 else 0.
        # Apply fixed angular impulse over 20 ms relative to initial drive.
        if impulse and push_at is not None and impulse_ms<=2*(k-push_at)<impulse_ms+20:
            d.xfrc_applied[1,4]+=impulse/.020
        d.ctrl[:]=applied/p.actuator_gear[:,0]
        for _ in range(4):
            mj.mj_step(p,d)
            stops.sample(d)
        if k<trigger:continue
        q=abs(np.degrees(np.array(a[:6])[hips]))
        gap=(d.geom_xpos[tires,2].min()-.068)*1000
        rows.append([(k-trigger)*2,lib.jump_phase(),lib.read_bal_length(0)*1000,
            lib.read_bal_length(1)*1000,gap,d.qpos[2]*1000,d.qvel[2],g[2],q.min(),q.max(),
            *np.degrees(a[12:14]),d.qvel[0],lib.read_bal_speed(),max(abs(out[i]) for i in hips),
            max(abs(applied[hips])),max(abs(omega[hips])),stops.ms,d.qpos[0],lib.read_tolerant(),a[0]*57.3,a[1]*57.3,a[14],a[15],out[2],out[5]])
        if stops.ms or lib.read_tolerant() or max(abs(a[12]),abs(a[13]))>.34:break
    r=np.array(rows)
    if trace:np.savetxt(trace,r,delimiter=',',fmt='%.4f',header="ms,phase,L,R,gap,z,vz,gz,qlo,qhi,P,R,v,est,cmd,act,rate,stop,x,tol,qa,qe,wx,wy,lw,rw")
    if not len(rows) and height is not None:
        # CH3 setup failed before CH5. Keep it in the denominator and
        # leave unavailable post-trigger measurements blank.
        r=np.full((1,26),np.nan)
        r[0,0]=2*(k-trigger)
    elif not len(rows): raise ValueError((speed,lib.status_text(),k))
    tail=r[-200:]
    ready=lib.jump_number()==1 and lib.jump_status()==b'END'
    ok=ready and len(rows)==window and r[:,4].max()>15 and not stops.ms and not lib.read_tolerant() and abs(r[:,10:12]).max()<12 and abs(tail[:,10:12]).max()<4 and abs(tail[:,12].mean()-(speed if release is None else 0.))<.17 and r[:,8].min()>27.5 and r[:,9].max()<83.5
    air=r[r[:,4]>1,10]
    extra={}
    if measure:
        air_idx=np.flatnonzero(r[:,4]>1.)
        push_idx=np.flatnonzero(r[:,1]==2)
        extra=dict(liftoff_ms=None,run_dx=None,tail_deg=abs(tail[:,10:12]).max(),carry_ok=0,at_2600=r[min(1299,len(r)-1),12],stop_at=None,brake_dx=None,approach=None,touch=None,after=None,air_dx=None,air_speed=None,touch_pitch=None,
                   push_ms=None,touch_ms=None,run_ok=0)
        if len(air_idx) and len(push_idx) and air_idx[-1]+101<len(r):
            i,j=air_idx[0],air_idx[-1]+1
            entry=r[max(0,push_idx[0]-35):push_idx[0],12].mean()
            vtouch=r[j-5:j+5,12].mean()
            vafter=r[j+50:j+100,12].mean()
            vflight=(r[j,18]-r[i,18])/((j-i)*.002)
            if release is not None:
                start=release//2
                active=np.flatnonzero(abs(r[start:,12])>.08)
                if len(active) and start+active[-1]+100<len(r):
                    stop=start+active[-1]+1
                    extra.update(stop_at=r[stop,0]-release,brake_dx=abs(r[stop,18]-r[start,18]))
            extra.update(liftoff_ms=r[i,0],run_dx=r[i,18]-r[0,18],approach=entry,touch=vtouch,after=vafter,air_dx=r[j,18]-r[i,18],
                         air_speed=vflight,touch_pitch=r[j,10],push_ms=r[push_idx[0],0],touch_ms=r[j,0],
                         carry_ok=int(ok and abs(vflight-entry)<.25 and abs(vtouch-entry)<.40
                                      and abs(vafter-entry)<.35),
                         run_ok=int(ok and abs(entry-speed)<.20 and abs(vflight-entry)<.25 and
                                    abs(vtouch-entry)<.40 and abs(vafter-entry)<.35))
    return dict(**extra,height=height,start_mm=r[0,2],end_mm=r[-1,2],perturb=perturb,at=at,impulse=impulse,impulse_ms=impulse_ms,moment=moment,fore=fore,slow=slow,notch=notch,
        airP=max(abs(air)) if len(air) else 0.,lean=air[-1] if len(air) else 0.,speed=speed,release=release,drag=drag,mu=mu,lag=lag,tau=tau,available=available,skew=skew,com=com,curve=curve,
        ok=int(ok),status=lib.jump_status().decode() if rows else 'PRE_CH5',reason=lib.status_text().decode(),ms=r[-1,0],count=lib.jump_number(),
        pulse=2*sum(r[:,1]==2),gap=r[:,4].max(),air_ms=2*sum(r[:,4]>1),rise=r[:,5].max()-r[0,5],
        minleg=r[:,2:4].min(),maxleg=r[:,2:4].max(),qlo=r[:,8].min(),qhi=r[:,9].max(),
        pitch=abs(r[:,10]).max(),roll=abs(r[:,11]).max(),cmd=r[:,14].max(),act=r[:,15].max(),
        rate=r[:,16].max(),stop=stops.ms,tol=lib.read_tolerant(),v0=r[0,12],vend=tail[:,12].mean(),dx=r[-1,18]-r[0,18])
def trial(args):
    dll,params=args
    with tempfile.TemporaryDirectory(dir=host.ROOT/'99-临时文件') as tmp:
        ctx=host.Context(Path(tmp),dll,None,None,None,None)
        try:return {k:round(float(v),4) if isinstance(v,(float,np.floating)) else v for k,v in simulate(ctx.fresh_full(),**params).items()}
        finally:ctx.unload()

def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--src',type=Path,required=True)
    ap.add_argument('--out',type=Path,required=True)
    ap.add_argument('--workers',type=int,default=8)
    ap.add_argument('--release',action='store_true')
    ap.add_argument('--low',action='store_true')
    args=ap.parse_args()
    path=args.out.resolve();path.mkdir(parents=True,exist_ok=False)
    host.FULL_USER=args.src.resolve()
    dll=host.build_full(path)
    cases=[]
    for speed in [0,.25,-.25,.5,-.5,.8,-.8]:
        for drag in (0,1):
            for opts in [{},{'mu':.45},{'mu':.9},{'available':10},{'available':5.2},
                         {'lag':2,'tau':4},{'lag':6,'tau':8},{'skew':.05},{'skew':-.05},
                         {'com':.003},{'com':-.003},{'curve':'strong'},
                         {'curve':'strong','lag':6,'tau':8},{'curve':'strong','lag':2,'tau':4},
                         {'com':.003,'skew':.05,'lag':6,'tau':8},{'com':-.003,'skew':.05,'lag':6,'tau':8}]:
                cases.append((dll,dict(speed=speed,drag=drag,**opts)))
    if args.release:
        cases=[(dll,dict(speed=speed,drag=drag,release=ms)) for speed in (.25,-.25,.5,-.5,.8,-.8)
               for drag in (0,1) for ms in (480,620,780)]
    if args.low:
        cases=[(dll,dict(speed=sign*v,drag=drag)) for v in (.05,.10,.15,.20,.35,.65)
               for sign in (1,-1) for drag in (0,1)]
    with ProcessPoolExecutor(args.workers) as pool,(path/'summary.csv').open('w',newline='') as f:
        passed=0
        for i,row in enumerate(pool.map(trial,cases)):
            if not i:w=csv.DictWriter(f,fieldnames=list(row));w.writeheader()
            w.writerow(row);f.flush()
            passed+=row['ok']
    print('Passed',passed,'of',len(cases))
    if passed!=len(cases):raise SystemExit(1)
if __name__=='__main__':main()
