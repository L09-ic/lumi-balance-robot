"""Simulation only: fast manoeuvres and unassisted takeoff with six torques."""
if __name__=='__main__':
    from runtime import use_project_env
    use_project_env()
import csv
import math as m
from collections import deque
import numpy as np
from bench import RESULT, Control, DT, RAD, ramp, mj, start
from plant import R,WIDTH,LEG,BODY,GEAR,MU,StopMonitor,RPM,UNLOADED,available_torque
WEIGHT=4.95*9.81
JUMP=0.8

class Trial(Control):
    def vertical(self,side,target,rate,l,dl,roll_force):
        h=self.h
        if not (0<=h<.25) or not self.pulse:
            return super().vertical(side,target,rate,l,dl,roll_force)
        # Extension followed by a bidirectional spring and damper. The wheels
        # must leave the ground due to internal torques, no state reset or kick.
        if h<self.pulse:
            f=self.force*(1+self.skew*side)
        else:
            f=(BODY/2+.35*LEG)*9.81+900*(target-l)+42*(rate-dl)
        if self.cushion and h>=self.cushion and h<self.cushion+.040:
            f-=self.pull
        return np.clip(f-side*roll_force,-40.,45.)

def motion(t,mode,v,w,r,reverse_at,hop_at,brake,brake_r):
    rise=ramp(t,.4,r)[0]
    fall=ramp(t,brake,brake_r)[0]
    speed=v*(rise-fall)
    bend=max(1.65,.9+r)
    yaw=w*(ramp(t,bend,.3)[0]-ramp(t,bend+1.15,.3)[0])
    if mode=='reverse':
        speed=v*(rise-2*ramp(t,reverse_at,r)[0]+ramp(t,5.4,r)[0])
    length,rate=.12,0.
    if mode=='jump':
        h=t-hop_at
        if h<0:
            a,b=ramp(h,-.58,.40)
            length,rate=.12-.015*a,-.015*b
        else:
            a,b=ramp(h,.25,.35)
            length,rate=.155-.035*a,-.035*b
    return length,rate,speed,yaw

def spans(mask):
    edges=np.flatnonzero(np.diff(np.r_[False,mask,False].astype(int)))
    return list(zip(edges[::2],edges[1::2]))

def run(name,mode='drive',v=0.,w=0.,r=.35,F=40.,pulse=80,lag=4,tau=.006,
        step=.0005,mu=MU,input_j=0.,skew=0.,save=False,hip_offset=0.,soft=0.,
        weight=.5,cushion=0.,pull=0.,brake_r=None,**kw):
    jumping=mode=='jump'
    at=JUMP if not v else 2.7
    p,d=start(step=step,mu=mu,input_j=input_j,com=(hip_offset,0),**kw)
    if soft:
        for geo in ['floor','Ltire','Rtire']:p.geom(geo).solref[0]=soft
    c=Trial(p);c.guards=False
    stops=StopMonitor(p)
    c.velocity_weight=weight;c.cushion=cushion;c.pull=pull
    c.force=F;c.pulse=pulse/1000 if jumping else 0.;c.skew=skew
    brake=4.6 if jumping else 3.15+r
    if brake_r is None:brake_r=r
    duration=(5. if jumping and not v else 9.6 if mode=='reverse' else brake+r+4.35)
    sub=round(DT/step)
    assert abs(sub*step-DT)<1e-10 and lag%2==0
    gears=p.actuator_gear[:,0]
    cap=p.actuator_ctrlrange[:,1]*gears
    dofs=p.jnt_dofadr[p.actuator_trnid[:,0]]
    applied=np.array([-1.,1.,0.,-1.,1.,0.])
    queue=deque([applied]*(lag//2))
    alpha=1-m.exp(-DT/tau) if tau else 1.
    wheels=[p.body(s+'wheel').id for s in 'LR']
    tires=[p.geom(s+'tire').id for s in 'LR']
    order=[p.joint(s+n).qposadr[0] for s in 'LR' for n in ('A','Ak','E','Ek','W')]
    history=[];samples=[];states=[]
    buf=np.zeros(6);twist=np.zeros(6)
    path=0.;prev=None;stop='';maxslip=0.;peak_ratio=0.
    for i in range(round(duration/DT)):
        t=i*DT
        c.h=round(t-at,6)
        cmd=motion(t,mode,v,w,r,2.75,at,brake,brake_r)
        try:u=c.step(d,cmd)
        except (ValueError,ZeroDivisionError):stop='linkage';break
        th,ph,roll,yaw,l1,l2,_,_,ref,yref=c.stats
        if max(abs(th),abs(ph),abs(roll))>35*RAD:
            stop='tilt_stop';break
        if not np.isfinite(u).all() or abs(d.time-t)>1e-6:stop='solver';break
        if save and i%5==0:states.append([t,*d.qpos[:7],*d.qpos[order]])
        queue.append(u)
        motor_speed=d.qvel[dofs]
        delayed=queue.popleft()
        applied=applied+alpha*(np.clip(delayed,-cap,cap)-applied)
        available=available_torque(cap,motor_speed,applied)
        effort=np.clip(applied,-available,available)
        d.ctrl[:]=effort/gears
        # Evaluate world-space motion independently of wheel odometry.
        pos=.5*(d.xpos[wheels[0],:2]+d.xpos[wheels[1],:2])
        ds=0. if prev is None else (pos[0]-prev[0])*m.cos(yaw)+(pos[1]-prev[1])*m.sin(yaw)
        path+=ds;prev=pos
        history.append((t,cmd[2],ds/DT,path,ref,th/RAD,ph/RAD,roll/RAD,yaw/RAD,yref/RAD,
                        1000*l1,1000*l2,1000*d.xpos[1,2],1000*d.subtree_com[1,2],
                        max(abs(effort[[0,1,3,4]])),max(abs(effort[[2,5]])),
                        max(abs(motor_speed[[0,1,3,4]]))*RPM,max(abs(motor_speed[[2,5]]))*GEAR*RPM,
                        max(abs(u)/cap),max(abs(effort-applied)),max(abs(motor_speed)/UNLOADED)))
        for j in range(sub):
            mj.mj_step(p,d)
            stops.sample(d)
            # Positions and contact impulses here refer to the pre-integration state.
            loads=[0.,0.]
            for idx,con in enumerate(d.contact):
                g=int(con.geom[1])
                if g not in tires:stop='chassis';continue
                a=tires.index(g)
                mj.mj_contactForce(p,d,idx,buf)
                loads[a]+=buf[0]
                if buf[0]>.1:
                    peak_ratio=max(peak_ratio,m.hypot(buf[1],buf[2])/buf[0])
                    bid=wheels[a]
                    mj.mj_objectVelocity(p,d,mj.mjtObj.mjOBJ_BODY,bid,twist,0)
                    x,y,z=con.pos-d.xpos[bid]; wx,wy,wz,vx,vy,_=twist
                    maxslip=max(maxslip,m.hypot(vx+wy*z-wz*y,vy+wz*x-wx*z))
            gap=min(d.xpos[b,2]-m.sqrt(R*R+(WIDTH**2/4-R*R)*d.xmat[b,7]**2) for b in wheels)
            samples.append((t+j*step,1000*gap,*loads,max(abs(d.efc_pos[:6]))*1e3))
        if stop:break
    a=np.asarray(history);b=np.asarray(samples)
    assert np.isfinite(a).all() and np.isfinite(b).all() and len(a)>5
    if save:
        np.savetxt(RESULT/(name+'_pose.csv'),states,delimiter=',',fmt='%.10g',
          header='t,x,y,z,qw,qx,qy,qz,LA,LAk,LE,LEk,LW,RA,RAk,RE,REk,RW',comments='')
        np.savetxt(RESULT/(name+'_trace.csv'),a,delimiter=',',fmt='%.8g',
          header='s,cmd_mps,actual_mps,path,ref,leg,pitch,roll,yaw,yaw_ref,L_mm,R_mm,hip_mm,com_mm,joint_Nm,wheel_Nm,joint_rpm,rotor_rpm,demand,derate,overspeed_ratio',comments='')
        if jumping:
            impact=b[(b[:,0]>=at-.1)&(b[:,0]<at+.7)]
            np.savetxt(RESULT/(name+'_load.csv'),impact,delimiter=',',fmt='%.8g',
                header='s,gap_mm,FL,FR,residual_mm',comments='')
    t=a[:,0];times,gap,left,right,res=b.T
    decel_at=5.4 if mode=='reverse' else brake
    target=target_position(v,mode,brake)+.5*v*(brake_r-r)
    decel_index=np.searchsorted(t,decel_at)
    stop_dist=stop_time=overshoot=None
    if v and decel_index<len(t) and not stop:
        direction=-1. if mode=='reverse' else 1.
        remaining=direction*(a[decel_index:,3]-a[decel_index,3])
        stop_dist=remaining.max()
        overshoot=max(0.,stop_dist-direction*(target-a[decel_index,3]))
        moving=np.flatnonzero(abs(a[:,2])>.05)
        if len(moving) and moving[-1]+1<len(t):
            stop_time=t[moving[-1]+1]-decel_at
    normal=left+right
    air=spans((gap>.1)&(normal<.1)&(times>at-.01))
    beg,end=max(air,key=lambda x:x[1]-x[0],default=(0,0))
    flight=(end-beg)*step
    landed=False;impact=0.;recovery=None;touch=None
    if end:
        hits=np.where(normal[end:]>.1)[0]
        if len(hits):
            tick=end+hits[0];touch=times[tick]
            impact=max(normal[tick:tick+round(.1/step)])
            landed=np.all(np.minimum(left,right)[-round(.3/step):]>.1)
            ok=(abs(a[:,5:8]).max(axis=1)<1)&(abs(a[:,10:12]-120).max(axis=1)<2)
            for lo,hi in spans(ok & (t>=touch)):
                if hi-lo>=100:
                    recovery=t[lo]-touch
                    break
    tail=a[t>=t[-1]-.5]
    final_deg=abs(tail[:,5:8]).max()
    yaw_error=abs(a[-1,8]-a[-1,9])
    dist_error=abs(path-target)
    peak_deg=abs(a[:,5:8]).max()
    low,high=a[:,10:12].min(),a[:,10:12].max()
    drop_ms=1000*step*np.count_nonzero((times>.05)&(np.minimum(left,right)<.1))
    cruise_end=2.6 if jumping or mode=='reverse' else brake-.1
    window=(t>=cruise_end-.4)&(t<cruise_end)
    cruise=a[window,2].mean() if window.any() else None
    reverse=(t>=4.7)&(t<5.1)
    back=a[reverse,2].mean() if reverse.any() and mode=='reverse' else None
    issues={'no_flight':jumping and (flight<.02 or max(gap)<1),
       'landing':jumping and end>0 and (not landed or recovery is None or recovery>1.),
       'posture':final_deg>1,'speed':max(abs(tail[:,2]))>.04,'path':dist_error>.03,
       'yaw':yaw_error>3,'stroke':low<92 or high>214,'margin':peak_deg>20,
       'unload':not jumping and drop_ms>10,'slip':maxslip>.1,
       'torque':max(a[:,18])>1,'motor_speed':max(a[:,20])>1 or max(a[:,19])>.001,
       'tracking':v>0 and (cruise is None or abs(cruise-v)>.15*v or
                           (mode=='reverse' and (back is None or abs(back+v)>.15*v))),
       'closure':max(res)>.5,'hip_stop':bool(stops.hits)}
    status=stop or '+'.join(k for k,val in issues.items() if val) or 'PASS'
    return dict(name=name,status=status,mode=mode,v=v,w=w,ramp_s=r,brake_s=brake_r,weight=weight,
        cushion_s=cushion,pull_N=pull,force_N=F if jumping else 0,
        pulse_ms=pulse if jumping else 0,skew=skew,lag_ms=lag,tau_ms=tau*1000,mu=mu,J=input_j,
        dt_ms=step*1000,soft_s=soft,com_x_mm=hip_offset*1000,end_s=t[-1]+DT,
        cruise=cruise,reverse=back,peak_mps=max(abs(a[:,2])),peak_deg=peak_deg,
        pitch_deg=max(abs(a[:,6])),roll_deg=max(abs(a[:,7])),final_deg=final_deg,
        path_m=path,error_mm=dist_error*1e3,yaw_deg=a[-1,8],yaw_error=yaw_error,
        Lmin=low,Lmax=high,unloaded_ms=drop_ms,gap_mm=max(0,max(gap)),air_ms=1000*flight,
        landing_s=touch,landing_N=impact,landing_bw=impact/WEIGHT,recover_s=recovery,
        peak_normal_N=max(normal),max_slip=maxslip,max_friction=peak_ratio,
        peak_joint_Nm=max(a[:,14]),peak_wheel_Nm=max(a[:,15]),joint_rpm=max(a[:,16]),
        rotor_rpm=max(a[:,17]),closure_mm=max(res),brake_travel_m=stop_dist,
        brake_to_rest_s=stop_time,overshoot_m=overshoot,
        peak_derate_Nm=max(a[:,19]),max_speed_ratio=max(a[:,20]),**stops.result())

def target_position(v,mode,brake):
    return v*(brake-.4) if mode!='reverse' else v*((2.75-.4)-(5.4-2.75))

def cases():
    for v in [.35,.6,.8,1.,1.2,1.6,2.,2.5]:
        yield f'sprint_{v:g}',dict(v=v)
    for v in [1.,1.2,1.5,2.,2.5,3.,3.5,4.]:
        yield f'smooth_{v:g}',dict(v=v,r=v*1.25,weight=.8)
    for v in [.6,.8,1.,1.2]:
        yield f'reverse_{v:g}',dict(mode='reverse',v=v)
    for v,w in [(.6,1.),(.8,1.),(.8,1.5),(1.,1.5),(.8,2.5)]:
        yield f'curve_{v:g}_{w:g}',dict(mode='turn',v=v,w=w)
    for span in [.2,.5,1.,1.5,2.]:
        yield f'brake_{span:g}',dict(mode='brake',v=2.,r=2.5,weight=.8,brake_r=span)
    for rate in [.4,.7,1.]:
        yield f'fast_curve_{rate:g}',dict(mode='turn',v=2.,r=2.5,weight=.8,w=rate)
    for name,opts in [('inertia',dict(input_j=1e-5)),('slow',dict(lag=10,tau=.01)),
                      ('lowgrip',dict(mu=.35)),('fine',dict(step=.00025))]:
        yield 'smooth2_'+name,dict(v=2.,r=2.5,weight=.8,**opts)
    for name,opts in [('step',dict(pulse=0)),('weak',dict(F=35,pulse=70)),('raw',{}),
                      ('strong',dict(F=45,pulse=90)),('max',dict(F=45,pulse=100)),
                      ('early',dict(cushion=.192,pull=30)),('late',dict(cushion=.200,pull=30))]:
        yield 'hop_'+name,dict(mode='jump',**opts)
    for name,opts in [('soft',{}),('fine',dict(step=.00025)),('finer',dict(step=.000125)),
                      ('compliant',dict(soft=.008)),('skew2',dict(skew=.02)),('skew5',dict(skew=.05)),
                      ('skew10',dict(skew=.1)),('offset',dict(hip_offset=.005)),
                      ('lag2',dict(lag=2)),('lag6',dict(lag=6)),('lag10',dict(lag=10)),
                      ('slow',dict(tau=.01)),('instant',dict(tau=0.,lag=0)),
                      ('inertia',dict(input_j=1e-5)),('lowgrip',dict(mu=.35)),
                      ('moving035',dict(v=.35)),('moving08',dict(v=.8)),('moving12',dict(v=1.2)),
                      ('combined',dict(v=.8,skew=.05,lag=6,input_j=1e-5))]:
        yield 'hop_'+name,dict(mode='jump',cushion=.196,pull=30,**opts)

SAVED={'sprint_0.8','sprint_1.6','smooth_2','brake_0.5','brake_1.5','fast_curve_0.7',
       'reverse_0.6','curve_0.8_1.5','hop_raw',
       'hop_soft','hop_fine','hop_strong','hop_skew5','hop_moving08','hop_combined'}

if __name__=='__main__':
    rows=[]
    for name,kw in cases():
        record=run(name,save=name in SAVED,**kw)
        rows.append(record)
        print(name,record['status'],*(round(record[k],3) for k in
              ('peak_deg','peak_mps','gap_mm','landing_N','max_slip')),flush=True)
    with (RESULT/'stress.csv').open('w',newline='') as file:
        writer=csv.DictWriter(file,fieldnames=rows[0])
        writer.writeheader();writer.writerows(rows)
    print(sum(x['status']=='PASS' for x in rows),'/',len(rows),'passed motion criteria')
