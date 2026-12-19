"""Independent per-substep checks, including the actual MuJoCo actuator forces."""
if __name__=='__main__':
    from runtime import use_project_env
    use_project_env()
import csv
import math
from dataclasses import replace
from bench import RESULT
from control import kinematics
from interactive import Simulation, EXPERIMENTAL, HIP, RPM, RATED_NM, mj, np, HEADER
from leap import PEAK, launch_limits

def check_curve():
    s=Simulation()
    for rpm,nm in [(0,18),(60,11.6),(120,5.2),(176,2.6),(232,0),(244,0)]:
        for sign in (-1,1):
            omega=np.full(6,sign*rpm/RPM)
            out=launch_limits(s.cap,omega,np.ones(6)*sign,PEAK)
            assert np.allclose(out[HIP],nm) and (out[[2,5]]==s.cap[[2,5]]).all()
            if rpm:
                brake=launch_limits(s.cap,omega,-np.ones(6)*sign,PEAK)
                assert np.allclose(brake,s.cap)
    assert s.jump('极限跳')
    for _ in range(300):s.step()
    assert s.hip_bound==PEAK
    s.reset()
    assert s.hip_bound==RATED_NM and s.ctrl.profile is None
    assert np.allclose(s.p.actuator_ctrlrange[HIP,1]*s.gears[HIP],RATED_NM)

def test(level,condition,*,inertia=0,estimate=None,skew=0,**kw):
    s=Simulation(**kw)
    s.inertia=inertia
    s.reset()
    if estimate is not None:s.ctrl.input_estimate=estimate
    for _ in range(400):s.step()
    ref=s.d.subtree_com[1,2]
    p=EXPERIMENTAL.get(level)
    assert s.jump(replace(p,peak=RATED_NM) if condition=='rated' else level)
    s.ctrl.skew=skew
    twist=np.zeros(6)
    rows=[]
    def sample(s,omega,effort,loads):
        d=s.d
        torque=d.actuator_force*s.gears
        assert np.allclose(torque,effort,atol=1e-8)
        if p:
            rpm=abs(omega[HIP])*RPM
            limit=np.interp(rpm,[0,120,232],[s.hip_bound,5.2,0])
            limit=np.where(omega[HIP]*torque[HIP]<0,5.2,limit)
            assert (abs(torque[HIP])<=limit+1e-8).all()
            if s.hip_bound>5.2:
                assert s.lag_ms<=round(s.ctrl.h*1000)<s.lag_ms+p.pulse
        slip=0.
        for con in d.contact:
            if con.geom[1] not in s.tires:continue
            i=s.tires.index(con.geom[1])
            if loads[i]<.1:continue
            b=s.wheels[i]
            mj.mj_objectVelocity(s.p,d,mj.mjtObj.mjOBJ_BODY,b,twist,0)
            x,y,z=con.pos-d.xpos[b]
            wx,wy,wz,vx,vy,_=twist
            slip=max(slip,math.hypot(vx+wy*z-wz*y,vy+wz*x-wx*z))
        a,b,c,e=d.qpos[s.hip_q]
        legs=[1000*kinematics(x,y)[0] for x,y in ((a,b),(c,e))]
        rows.append((d.time-s.step_size-1.38,1000*(d.subtree_com[1,2]-ref),
                     s.hip_bound,max(abs(torque[HIP])),max(abs(omega[HIP]))*RPM,
                     max(abs(d.efc_pos[:6]))*1000,slip,*legs,*loads,abs(math.degrees(s.ctrl.stats[3]))))
    s.observer=sample
    for _ in range(1150):
        s.step()
        if s.error:break
    a=np.asarray(rows)
    if condition=='base':
        # Continue checking contact for one full second after touchdown,
        # including the period after the interactive jump state exits.
        assert s.landed_at is not None
        elapsed=a[:,0]+1.38-s.landed_at
        later=a[(elapsed>=.15)&(elapsed<=1.),9:11].sum(axis=1)
        assert elapsed[-1]>1 and later.min()>.1 and later.max()<=s.landing_peak
    if condition=='base':
        np.savetxt(RESULT/f'leap_{level}_substeps.csv',a,delimiter=',',fmt='%.8g',
                   header='s_relative,com_rise_mm,static_Nm,hip_Nm,rpm,closure_mm,slip_mps,L_mm,R_mm,L_N,R_N,yaw_abs_deg',comments='')
        np.savetxt(RESULT/f'leap_{level}_trace.csv',s.telemetry,delimiter=',',fmt='%.8g',header=HEADER,comments='')
    steady=all(max(map(abs,r[1:4]))<1 and abs(r[4])<.04 and max(abs(v-120) for v in r[5:7])<2 and r[7]>1
               for r in list(s.telemetry)[-150:])
    lo,hi=a[:,7:9].min(),a[:,7:9].max()
    passed=(not s.error and not s.stops.hits and lo>=92 and hi<=214 and s.landed_at is not None
            and steady and s.peak<10 and a[:,4].max()<232 and s.rebound<1)
    result=dict(level=level,condition=condition,passed=bool(passed),gap_mm=s.jump_gap,
        com_rise_mm=a[:,1].max(),air_ms=s.air_ms,landing_N=s.landing_peak,rebound_mm=s.rebound,
        thrust_normal_N=a[(a[:,0]>=0)&(a[:,0]<.1),9:11].sum(axis=1).max(initial=0),
        torque_Nm=a[:,3].max(),over_rated_ms=(a[:,3]>5.200001).sum()*1000*s.step_size,
        rpm=a[:,4].max(),min_mm=lo,max_mm=hi,tilt_deg=s.peak,yaw_deg=a[:,11].max(),
        slip_mps=a[:,6].max(),closure_mm=a[:,5].max(),hits=' '.join(sorted(s.stops.hits)),error=s.error)
    assert s.hip_bound==RATED_NM
    if p and condition=='base':
        assert passed and 5.2<s.hip_peak<=18 and np.isclose(s.hip_peak,a[:,3].max())
        assert np.isclose((a[:,2]>5.2).sum()*1000*s.step_size,p.pulse)
    return {k:round(float(v),5) if isinstance(v,(float,np.floating)) else v for k,v in result.items()}

def plot():
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    plt.rcParams.update({'font.family':'Microsoft YaHei','axes.unicode_minus':False,
                         'axes.spines.top':False,'axes.spines.right':False,
                         'axes.edgecolor':'#c4d1da','text.color':'#153449',
                         'xtick.color':'#536b7a','ytick.color':'#536b7a'})
    fig,axes=plt.subplots(2,2,figsize=(12,6.8),layout='constrained')
    fig.suptitle('静止起跳   /   双轮净空、关节出力与落地冲击',fontsize=17,weight='bold')
    for name,color in [('高跳','#74889c'),('补偿跳','#008582'),('极限跳','#d4591d')]:
        trace=np.genfromtxt(RESULT/f'leap_{name}_trace.csv',delimiter=',',names=True)
        a=np.loadtxt(RESULT/f'leap_{name}_substeps.csv',delimiter=',',skiprows=1)
        t=a[:,0]*1000
        axes[0,0].plot((trace['s']-1.38)*1000,trace['gap_mm'],color=color,label=name,lw=2)
        axes[0,1].plot(t,a[:,7],color=color,lw=1.7)
        axes[1,1].plot(t,a[:,9]+a[:,10],color=color,lw=1.6)
    axes[0,0].legend(frameon=False,ncol=3,loc='upper right')
    axes[0,0].set_ylim(-6,222)
    for value in (92,214):axes[0,1].axhline(value,color='#a85527',ls=':',lw=1)
    axes[1,0].plot(t,a[:,3],color=color,lw=2,label='四关节最大绝对力矩')
    axes[1,0].axhline(5.2,color='#74889c',ls='--',label='额定 5.2')
    axes[1,0].legend(frameon=False,loc='upper right')
    for ax,title,xlim in zip(axes.flat,['双轮净空  (mm)','左侧腿长 OC  (mm)','极限跳关节输出  (N·m)','双轮法向合力  (N)'],
                             [(-10,500),(-10,500),(0,90),(150,475)]):
        ax.set_title(title,loc='left',weight='bold',pad=9)
        ax.set_xlabel('距蹬伸指令  (ms)')
        ax.set_xlim(*xlim)
        ax.grid(axis='y',color='#e6eef2')
    fig.savefig(RESULT/'leap_compare.png',dpi=145)
    plt.close(fig)

if __name__=='__main__':
    check_curve()
    cases={'base':{},'half_step':dict(step=.00025),'rated':{},'lag2':dict(lag_ms=2),
           'lag6':dict(lag_ms=6),'tau5':dict(tau_ms=5),'tau7':dict(tau_ms=7),'skew2':dict(skew=.02),
           **{f'J{i}':dict(inertia=i*1e-6) for i in (1,3,5,10,20)},
           'J10_est0':dict(inertia=1e-5,estimate=0.),'J10_est8':dict(inertia=1e-5,estimate=8e-6)}
    rows=[test('高跳','base')]
    for name in EXPERIMENTAL:
        for key,opts in cases.items():
            rows.append(test(name,key,**opts))
            if key=='base':print(rows[-1],flush=True)
    with (RESULT/'leap_check.csv').open('w',newline='',encoding='utf-8-sig') as f:
        writer=csv.DictWriter(f,fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)
    plot()
