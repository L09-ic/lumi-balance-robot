"""Offline regression suite. Run from any directory with python bench.py."""
import csv
from collections import deque
import numpy as np
from plant import HERE, DT, MU, CAD_D, CAD_ANGLE, GEAR, INPUT_J, model, start, mj, m
from control import Control
from plant import StopMonitor

RESULT=HERE/'results'
RESULT.mkdir(exist_ok=True)
RAD=m.pi/180
def ramp(t,t0,span):
    a=max(0,min(1,(t-t0)/span))*m.pi
    return .5*(1-m.cos(a)),.5*m.pi/span*m.sin(a)

def command(t,kind,length):
    delta=rate=v=w=0
    if kind in ('lift','mixed','range'):
        for t0,amt in ((.45,.08),(2.25,-.10),(4.1,.02)):
            if kind=='range': amt={.45:.094,2.25:-.122,4.1:.028}[t0]
            a,b=ramp(t,t0,1.15)
            delta+=amt*a
            rate+=amt*b
    pulse=ramp(t,.5,.65)[0]-ramp(t,2.35,.65)[0]
    if kind in ('forward','back','mixed','fast'):
        v=dict(forward=.35,back=-.35,mixed=.22,fast=1.2)[kind]*pulse
    if kind in ('left','right','mixed'):
        w=dict(left=.6,right=-.6,mixed=.38)[kind]*pulse
    return length+delta,rate,v,w

def cases():
    cad=dict(length=CAD_D,theta=CAD_ANGLE)
    return [
     ('stand',{}),('pitch5',dict(pitch=5*RAD)),('pitch_m5',dict(pitch=-5*RAD)),
     ('theta5',dict(theta=5*RAD)),('roll3',dict(roll=3*RAD)),('cad',cad),
     ('lift',{}),('forward',{}),('back',{}),('left',{}),('right',{}),('mixed',{}),
     ('push',dict(force=(10,0))),('side',dict(force=(0,6))),
     ('range_guard',dict(kind='range')),('speed_guard',dict(kind='fast')),
     ('range',dict(guards=False)),('fast',dict(guards=False)),('impact',dict(force=(24,0))),
     ('roll_old',dict(roll=3*RAD,old_roll=True)),
     ('flat_turn',dict(kind='left',flat=True)),('weak_sync',dict(kind='left',weak=True)),
     ('flat_weak',dict(kind='left',flat=True,weak=True)),
     ('com_fwd5',dict(com=(.005,0))),('com_trim5',dict(com=(.005,0),cal=.005)),
     ('com_trim_m5',dict(com=(-.005,0),cal=-.005)),
     ('com_up20',dict(com=(0,.02),pitch=5*RAD)),
     ('motor_lag',dict(kind='mixed',lag=4,tau=.006)),
     ('cad_motor',dict(**cad,lag=4,tau=.006)),
     ('push_motor',dict(force=(10,0),lag=4,tau=.006)),
     ('imu_half',dict(bias=.5*RAD)),('imu_one',dict(bias=RAD)),
     ('corner',dict(kind='mixed',lag=4,tau=.006,pitch=3*RAD,com=(0,.01),inertia=2,force=(5,2))),
     ('cad_mu035',dict(**cad,mu=.35)),
     ('inertia2',dict(inertia=2,kind='mixed')),
     ('fine',dict(kind='mixed',step=.00025)),
     ('low_mu',dict(kind='mixed',mu=.35)),('slip',dict(force=(24,0),mu=.15)),
     *[('lag'+str(ms),dict(kind='mixed',lag=ms)) for ms in (2,4,6,8,10,16,20)],
     *[('cadlag'+str(ms),dict(**cad,lag=ms)) for ms in (4,8,12,16,20,24,30)]]

HEADER=('t theta pitch roll yaw left right odom speed ref_path ref_yaw target vref wref '
        'x y actual_path normal_L normal_R friction_ratio slip_mps closure_mm '
        'LA LE LW RA RE RW joint_request wheel_request '
        'LW_out_rad_s RW_out_rad_s LW_rotor_rpm RW_rotor_rpm').split()

def run(name,kind=None,length=.12,force=(0,0),lag=0,weak=False,duration=7.,save=False,
        cal=0.,guards=True,tau=0.,old_roll=False,bias=0.,weight=.5,**kw):
    kind=kind or name
    plant,d=start(length=length,**kw)
    ctrl=Control(plant)
    stops=StopMonitor(plant)
    ctrl.guards=guards
    ctrl.com_x=cal
    ctrl.pitch_bias=bias
    ctrl.velocity_weight=weight
    if old_roll: ctrl.roll_gains=(45.,3.4,9.)
    if weak: ctrl.sync=(2.2,.07)
    sub=round(DT/plant.opt.timestep)
    assert abs(sub*plant.opt.timestep-DT)<1e-10
    # Preload gravity at the commanded pose. Delay the feedback path only.
    initial=np.array([-1.,1.,0.,-1.,1.,0.])
    hist=deque([initial]*(lag//2))
    gear=plant.actuator_gear[:,0]
    shaft_idx=[plant.joint(s+'W').dofadr[0] for s in 'LR']
    effort=initial.copy()
    alpha=1-m.exp(-DT/tau) if tau else 1.
    lim=plant.actuator_ctrlrange[:,1]*gear
    tire={plant.geom(s+'tire').id:i for i,s in enumerate('LR')}
    wheel=[plant.body(s+'wheel').id for s in 'LR']
    mu=kw.get('mu',MU)
    buf=np.zeros(6); twist=np.zeros(6)
    trace=[];states=[]; travel=0; last=None;reason=''
    for i in range(round(duration/DT)+1):
        t=i*DT
        cmd=command(t,kind,length)
        try: requested=ctrl.step(d,cmd)
        except (ValueError,ZeroDivisionError):
            reason='linkage';break
        hist.append(requested)
        cmd=ctrl.effective
        # The controller and logs stay in output-shaft units. Only the MuJoCo
        # motor block needs ideal input torque, as its gear applies the ratio.
        effort+=alpha*(np.clip(hist.popleft(),-lim,lim)-effort)
        d.ctrl[:]=effort/gear
        rel=d.qvel[shaft_idx]
        d.xfrc_applied[1,:2]=force if .8<=t<.9 else (0.,0.)
        # Report only, not fed back to the controller.
        th,ph,roll,yaw=ctrl.stats[:4]
        # Evaluate physical angles even when testing a biased sensor.
        th-=bias
        ph-=bias
        pos=(d.xpos[wheel[0],:2]+d.xpos[wheel[1],:2])*.5
        if last is not None: travel+=(pos[0]-last[0])*m.cos(yaw)+(pos[1]-last[1])*m.sin(yaw)
        last=pos
        normal=[0.,0.]; ratio=slip=0.
        for j,con in enumerate(d.contact):
            g=int(con.geom[1])
            if g not in tire: reason='body_contact';continue
            idx=tire[g];bid=wheel[idx]
            mj.mj_contactForce(plant,d,j,buf)
            if buf[0]<1.e-5:continue
            normal[idx]+=buf[0]
            assert abs(con.friction[0]-mu)<1e-9
            ratio=max(ratio,m.hypot(buf[1],buf[2])/buf[0])
            mj.mj_objectVelocity(plant,d,mj.mjtObj.mjOBJ_BODY,bid,twist,0)
            x,y,z=con.pos-d.xpos[bid]
            a,b,c,u,v,_=twist
            slip=max(slip,m.hypot(u+b*z-c*y,v+c*x-a*z))
        closure=max(abs(d.efc_pos[:6]))*1000
        trace.append((t,th,ph,*ctrl.stats[2:],cmd[0],*cmd[2:],*pos,travel,*normal,ratio,slip,closure,
                      *effort,max(abs(requested[[0,1,3,4]])),max(abs(requested[[2,5]])),
                      *rel,*(rel*(GEAR*30/m.pi))))
        if save and i%5==0:
            # Replay in CAD coordinates. Export active and passive angles, not controller inputs.
            q=[d.joint(s+n).qpos[0] for s in 'LR' for n in ('A','Ak','E','Ek','W')]
            states.append([t,*d.qpos[:7],*q])
        if max(abs(th),abs(ph),abs(roll))>35*RAD: reason='tilt'
        if not np.isfinite(d.qpos).all() or abs(d.time-t)>1e-6:reason='solver'
        if reason or t>=duration:break
        for _ in range(sub):
            mj.mj_step(plant,d)
            stops.sample(d)
    a=np.asarray(trace)
    assert np.all(np.isfinite(a)) and a.shape[1]==len(HEADER)
    if save:
        np.savetxt(RESULT/(name+'.csv'),a,delimiter=',',header=','.join(HEADER),comments='',fmt='%.8g')
        np.savetxt(RESULT/(name+'_pose.csv'),states,delimiter=',',fmt='%.10g',
                   header='t,x,y,z,qw,qx,qy,qz,LA,LAk,LE,LEk,LW,RA,RAk,RE,REk,RW',comments='')
    rec=dict(zip(HEADER,a.T))
    end=a[-1,0]
    last_half=a[:,0]>=end-.5
    tail=lambda k:max(abs(rec[k][last_half]))
    err_yaw=abs(rec['yaw'][-1]-rec['ref_yaw'][-1])/RAD
    path_err=abs(rec['actual_path'][-1]-rec['ref_path'][-1])
    errL=np.maximum(abs(rec['left']-rec['target']),abs(rec['right']-rec['target']))
    final=max(max(abs(rec['theta'][last_half]-ctrl.trim)),tail('pitch'),tail('roll'))/RAD
    airborne=np.minimum(rec['normal_L'],rec['normal_R'])<.1
    loss=np.count_nonzero(airborne & (rec['t']>.05))*DT
    longest=max(rec['left'].max(),rec['right'].max())
    shortest=min(rec['left'].min(),rec['right'].min())
    checks={'posture':final>1,'speed':tail('speed')>.04,'distance':path_err>.03,
            'angle_margin':np.abs(a[:,1:4]).max()>20*RAD,
            'heading':err_yaw>3,'height':max(errL)>.008 or max(errL[last_half])>.002,
            'stroke':longest>.214 or shortest<.092,'lift_off':loss>.01,
            'slip':max(rec['slip_mps'])>.1,'closure':max(rec['closure_mm'])>.5,
            'saturation':max(rec['joint_request'])>lim[0] or max(rec['wheel_request'])>lim[2]}
    checks['hip_stop']=bool(stops.hits)
    issues=reason or '+'.join(k for k,v in checks.items() if v)
    return dict(name=name,status=issues or 'PASS',mu=mu,lag_ms=lag,tau_ms=tau*1000,end_s=end,
        peak_tilt_deg=np.abs(a[:,1:4]).max()/RAD,final_deg=final,
        length_min_mm=shortest*1e3,length_max_mm=longest*1e3,height_err_mm=max(errL)*1e3,
        path_m=rec['actual_path'][-1],path_err_mm=path_err*1e3,yaw_deg=rec['yaw'][-1]/RAD,
        peak_travel_mm=max(abs(rec['actual_path']))*1e3,
        overshoot_mm=max(0.,max(abs(rec['actual_path']))-abs(rec['ref_path'][-1]))*1e3,
        yaw_err_deg=err_yaw,peak_friction=max(rec['friction_ratio']),peak_slip=max(rec['slip_mps']),
        unloaded_ms=loss*1000,closure_mm=max(rec['closure_mm']),
        peak_joint=np.abs(a[:,[22,23,25,26]]).max(),peak_wheel=np.abs(a[:,[24,27]]).max(),
        wheel_cap_Nm=lim[2],peak_rotor_rpm=np.abs(a[:,-2:]).max(),
        input_J=kw.get('input_j',INPUT_J),reflected_J=kw.get('input_j',INPUT_J)*GEAR**2,**stops.result())

def transmission_cases():
    # Sensitivity grid, not measured DM rotor values. The nominal model
    # already includes the tire and output hardware as an equivalent disk.
    trials=[('cad',dict(length=CAD_D,theta=CAD_ANGLE)),('mixed',{}),
            ('forward',{}),('push',dict(force=(10,0)))]
    for j in (0.,1e-6,5e-6,10e-6,20e-6,40e-6):
        for kind,kw in trials:
            yield run(kind,input_j=j,**kw)
    for scale in (.8,.5,.25):
        for kind,kw in trials:
            yield run(kind,cap_scale=scale,**kw)

if __name__=='__main__':
    (HERE/'robot.xml').write_text(model(),encoding='utf8')
    rows=[]
    for name,kw in cases():
        row=run(name,save=name in ('stand','cad','forward','back','left','right','lift','push','mixed','slip'),**kw)
        print(name,row['status'],*(round(row[k],3) for k in ['final_deg','height_err_mm','path_m','yaw_deg','peak_slip','closure_mm']),flush=True)
        rows.append(row)
    with (RESULT/'summary.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(rows)
    with (RESULT/'transmission.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(transmission_cases())
    with (RESULT/'stopping.csv').open('w',newline='') as f:
        w=csv.writer(f); w.writerow(['name','velocity_weight','overshoot_mm','end_error_mm','peak_deg'])
        for kind in ['forward','mixed']:
            for value in [1.,.8,.65,.5,.3]:
                r=run(kind,weight=value)
                w.writerow([kind,value,r['overshoot_mm'],r['path_err_mm'],r['peak_tilt_deg']])
