"""Interactive six-motor simulation. No hardware I/O."""
import math
from collections import deque
import numpy as np
from plant import mj, start, DT, R, WIDTH, StopMonitor, HIP_NAMES, STOP_DEG, RPM, RATED, available_torque
from stress import motion
from leap import JumpTrial, Profile, HIP, RATED_NM, launch_limits, EXPERIMENTAL

HEADER='s,leg_deg,pitch_deg,roll_deg,v_mps,left_mm,right_mm,normal_N,push_x_N,push_y_N,mu,input_J,command_mps,command_rad_s,target_mm,hip_peak_Nm,wheel_peak_Nm,LA_deg,LE_deg,RA_deg,RE_deg,stop_mask,jump_pulse_ms,gap_mm,left_output_rpm,right_output_rpm,hip_static_limit_Nm,hip_max_abs_rpm,normal_peak_2ms_N'
# Round the 24 V rated road speed down to a slider tick. Keep no-load reserve.
SPEED_LIMIT=math.floor(RATED[2]*R*20)/20
ACCEL=.60
# Pulse and cushion start in milliseconds, both relative to push-off.
JUMPS={'轻跳':(76,182),'标准':(80,196),'增强':(84,212),'高跳':(88,228)}
def approach(x, goal, rate):
    return x+max(-rate*DT,min(rate*DT,goal-x))

class Simulation:
    def __init__(self,*,step=.0005,lag_ms=4,tau_ms=6):
        self.step_size=step
        self.lag_ms=lag_ms
        self.tau_ms=tau_ms
        self.sub=round(DT/step)
        assert abs(step*self.sub-DT)<1e-10 and lag_ms>=0 and lag_ms%2==0
        self.mu=.7
        self.inertia=0
        self.reset()

    def reset(self):
        self.p,self.d=start(mu=self.mu,input_j=self.inertia,step=self.step_size)
        p=self.p
        self.ctrl=JumpTrial(p)
        self.ctrl.input_estimate=self.inertia
        self.ctrl.guards=False
        self.ctrl.velocity_weight=.95
        self.wheel_rpm=0.
        self.hip_torque=0.
        self.hip_peak=0.
        self.hip_bound=RATED_NM
        self.observer=None
        self.unloaded_ms=0.
        self.ctrl.cushion=.196
        self.ctrl.pull=30.
        self.ctrl.force=40.
        self.ctrl.skew=0.
        self.ctrl.pulse=.080
        self.jump_at=None
        self.jump_stage='待命'
        self.jump_gap=self.air_ms=self.air_run=self.landing_peak=self.rebound=0.
        self.landed_at=None
        self.stops=StopMonitor(p)
        self.hip_q=[int(p.joint(k).qposadr[0]) for k in HIP_NAMES]
        self.stop_mask=0
        self.flash_until=np.full(8,-1.)
        self.last_stop=''
        self.margin=13.65
        self.gears=p.actuator_gear[:,0]
        self.cap=p.actuator_ctrlrange[:,1]*self.gears
        self.dofs=p.jnt_dofadr[p.actuator_trnid[:,0]]
        self.effort=np.array([-1.,1.,0.,-1.,1.,0.])
        self.queue=deque([self.effort.copy()]*(self.lag_ms//2))
        self.alpha=1-math.exp(-DT*1000/self.tau_ms) if self.tau_ms else 1.
        self.wheels=[p.body(s+'wheel').id for s in 'LR']
        self.tires=[p.geom(s+'tire').id for s in 'LR']
        self.buf=np.zeros(6)
        self.v=self.w=self.target_v=self.target_w=0.
        self.length=self.target_length=.12
        self.force=np.zeros(2)
        self.remaining=0
        self.error=''
        self.telemetry=deque(maxlen=round(60/DT))
        self.ticks=0
        self.prev=None
        self.peak=self.load_peak=0.
        self.last_push=-10.
        self.recovery=None
        self.good=0
        self.state=(0.,0.,0.,0.,0.,120.,120.,0.)

    def friction(self, value):
        self.mu=value
        self.p.geom_friction[[self.p.geom('floor').id,*self.tires],0]=value

    def push(self,direction,newtons,ms):
        # Horizontal impulse at the chassis COM. Freeze heading at trigger time.
        x,y=self.d.xmat[1,[0,3]]
        self.force=newtons*(np.array([[x,-y],[y,x]])@direction)/math.hypot(x,y)
        self.remaining=round(.001*ms/DT)
        self.last_push=self.ticks*DT+self.remaining*DT
        self.good=0
        self.recovery=None
        self.peak=self.load_peak=0.

    def stationary(self):
        return max(abs(self.v),abs(self.w),abs(self.target_v),abs(self.target_w),
                   abs(self.state[4]))<.04 and not self.remaining

    def jump(self,level='标准'):
        if self.error or self.jump_at is not None:return False
        p=level if isinstance(level,Profile) else EXPERIMENTAL.get(level)
        if p and not self.stationary():return False
        self.ctrl.profile=p
        pulse,when=(p.pulse,p.cushion) if p else JUMPS[level]
        self.hip_peak=0.
        self.ctrl.pulse=pulse/1000
        self.ctrl.cushion=when/1000
        # Move to the reference height without a step in the length setpoint.
        prep=math.ceil(abs(self.length-.12)/(.07*DT))
        self.jump_at=(self.ticks+prep)*DT+.58
        self.jump_stage='预备' if prep else '下蹲'
        self.load_peak=self.jump_gap=self.air_ms=self.air_run=self.landing_peak=self.rebound=0.
        self.landed_at=None
        return True

    def hip_ceiling(self,bound):
        if self.hip_bound!=bound:
            self.hip_bound=bound
            high=bound/self.gears[HIP]
            self.p.actuator_ctrlrange[HIP,0]=-high
            self.p.actuator_ctrlrange[HIP,1]=high

    def flight_sample(self,t,normal):
        d=self.d
        gap=max(0.,1000*min(d.xpos[b,2]-math.sqrt(R*R+(WIDTH**2/4-R*R)*d.xmat[b,7]**2)
                            for b in self.wheels))
        if self.landed_at is None:
            if gap>.1 and normal<.1:
                self.air_run+=self.p.opt.timestep*1000
                self.air_ms=max(self.air_ms,self.air_run)
                self.jump_gap=max(self.jump_gap,gap)
                self.jump_stage='腾空'
            else:
                self.air_run=0.
                if self.air_ms>=20 and normal>.1:
                    self.landed_at=t
        if self.landed_at is not None:
            self.rebound=max(self.rebound,gap)
            if self.ctrl.profile or t-self.landed_at<.1-1e-9:
                self.landing_peak=max(self.landing_peak,normal)
            if t-self.landed_at<.1-1e-9:
                self.jump_stage='落地缓冲'
            else:self.jump_stage='恢复'
        return gap

    def step(self):
        if self.error:return
        t=self.ticks*DT
        p,d,c=self.p,self.d,self.ctrl
        target=max(-SPEED_LIMIT,min(SPEED_LIMIT,self.target_v))
        # Ease into a high cruising speed, but never slow down a stop request.
        rate=ACCEL
        if abs(target)>2 and abs(target)>abs(self.v):
            rate=min(rate,max(.001,abs(target-self.v)/.75))
        self.v=approach(self.v,target,rate)
        self.w=approach(self.w,self.target_w,2.2)
        old=self.length
        self.length=approach(old,.12 if self.jump_at is not None else self.target_length,.07)
        rate=(self.length-old)/DT
        c.h=-1.
        if self.jump_at is not None:
            c.h=round(t-self.jump_at,6)
            if -.58<=c.h<0:
                self.jump_stage='下蹲'
                if c.h>=-.40 and (self.stop_mask or (c.profile and not self.stationary())):
                    self.jump_at=None
                    c.profile=None
                    self.jump_stage='触限取消' if self.stop_mask else '移动取消'
            if self.jump_at is not None and c.h>=-.58:
                self.length,rate=(c.profile.target(c.h) if c.profile else
                                  motion(c.h,'jump',0,0,.35,0,0.,0,.35)[:2])
                if c.h==0:self.jump_stage='蹬伸'
                if c.h>=(.90 if c.profile else .80):
                    self.jump_at=None
                    c.profile=None
                    self.jump_stage='已落地' if self.landed_at is not None else '未完成起落'
        try:
            u=c.step(d,(self.length,rate,self.v,self.w))
        except (ValueError,ZeroDivisionError):
            self.hip_ceiling(RATED_NM)
            self.error='连杆几何异常'
            return
        a,b,r,y,l1,l2=c.stats[:6]
        angles=np.degrees([a,b,r])
        if not np.isfinite(u).all() or abs(d.time-t)>1e-5:self.error='求解异常'
        elif max(abs(angles))>35:self.error='倾角超过 35°'
        elif min(l1,l2)<.092 or max(l1,l2)>.214:self.error='腿长超出行程'
        if self.error:
            self.hip_ceiling(RATED_NM)
            return
        self.queue.append(u)
        delayed=self.queue.popleft()
        # Align the temporary limit with the delayed push command. No boost
        # while crouching, retracting, landing, driving or after a reset.
        pms=round(c.h*1000)-self.lag_ms
        boost=c.profile is not None and 0<=pms<c.profile.pulse
        self.hip_ceiling(c.profile.peak if boost else RATED_NM)
        bounds=self.cap.copy() if boost else self.cap
        if boost:bounds[HIP]=self.hip_bound
        self.effort+=self.alpha*(np.clip(delayed,-bounds,bounds)-self.effort)
        omega=d.qvel[self.dofs]
        limit=available_torque(self.cap,omega,self.effort)
        effort=np.clip(self.effort,-limit,limit)
        rpm=omega[[2,5]]*RPM
        hip_rpm=max(abs(omega[HIP]))*RPM
        self.wheel_rpm=max(abs(rpm))
        self.hip_torque=0. if c.profile else max(abs(effort[HIP]))
        d.ctrl[:]=effort/self.gears
        d.xfrc_applied[1,:2]=self.force if self.remaining else 0.
        if self.remaining:self.remaining-=1
        pos=d.xpos[self.wheels,:2].mean(axis=0)
        v=0. if self.prev is None else (pos-self.prev)@[math.cos(y),math.sin(y)]/DT
        self.prev=pos
        peak=0.
        gap=0.
        hip=np.degrees(d.qpos[self.hip_q])
        hip[::2]=180-hip[::2]
        self.margin=min(hip.min()-STOP_DEG[0],STOP_DEG[1]-hip.max())
        self.stop_mask=0
        for sub in range(self.sub):
            if c.profile:
                omega=d.qvel[self.dofs]
                limit=launch_limits(self.cap,omega,self.effort,self.hip_bound) if boost else available_torque(self.cap,omega,self.effort)
                effort=np.clip(self.effort,-limit,limit)
                d.ctrl[:]=effort/self.gears
                self.hip_torque=max(self.hip_torque,max(abs(effort[HIP])))
                if boost:self.effort[HIP]=effort[HIP]
            mj.mj_step(p,d)
            self.stop_mask|=self.stops.sample(d)
            loads=[0.,0.]
            for k,con in enumerate(d.contact):
                if con.geom[1] not in self.tires:
                    self.error='机身触地'
                    continue
                mj.mj_contactForce(p,d,k,self.buf)
                loads[self.tires.index(con.geom[1])]+=self.buf[0]
            normal=sum(loads)
            if t>.05 and min(loads)<.1:
                self.unloaded_ms+=p.opt.timestep*1000
            peak=max(peak,normal)
            if self.jump_at is not None and c.h>=0:
                gap=max(gap,self.flight_sample(t+sub*p.opt.timestep,normal))
            if self.observer is not None:self.observer(self,omega,effort,loads)
        if self.jump_at is not None:
            self.hip_peak=max(self.hip_peak,self.hip_torque)
        if self.stop_mask:
            labels=[]
            for i,k in enumerate(HIP_NAMES):
                if self.stop_mask & (1<<i):
                    upper=hip[i]>sum(STOP_DEG)/2
                    self.flash_until[i+4*int(upper)]=t+.4
                    labels.append(k+('伸' if upper else '屈'))
            self.last_stop=' '.join(labels)
        if self.stops.over_deg>.5:self.error='限位穿透超过 0.5°'
        if self.error:self.hip_ceiling(RATED_NM)
        self.load_peak=max(self.load_peak,peak)
        self.peak=max(self.peak,max(abs(angles)))
        self.state=(t,*angles,v,1000*l1,1000*l2,normal)
        self.telemetry.append((*self.state,*d.xfrc_applied[1,:2],self.mu,self.inertia,
                               self.v,self.w,self.length*1000,self.hip_torque,
                               max(abs(effort[[2,5]])),*hip,self.stop_mask,
                               c.pulse*1000 if self.jump_at is not None else 0.,gap,*rpm,
                               self.hip_bound,hip_rpm,peak))
        if t>=self.last_push>=0 and self.recovery is None:
            steady=(max(abs(angles))<1 and abs(v)<.04 and abs(self.w)<.01 and
                    abs(self.v)<.01 and max(abs(l1-self.target_length),abs(l2-self.target_length))<.002)
            self.good=self.good+1 if steady else 0
            if self.good>=100:self.recovery=max(0.,t-self.last_push-99*DT)
        self.ticks+=1
