"""Offline comparison of breakaway assistance at 500 Hz. Never opens a port."""
from collections import deque
from pathlib import Path
import ctypes as ct
import os
import tempfile
import numpy as np
import verify as v


def geared(pitch,rotor,gap,com=0.):
    """Split each wheel into its driven hub and tire, with angular play.
    Angles are referred to the output shaft. Encoder reads the hub.
    Gap is the full flank-to-flank play in degrees, not a measured value.
    """
    import plant
    if not gap:
        return v.start(pitch=pitch*v.DEG,input_j=rotor,com=(com,0.))
    assert rotor>0.
    xml=plant.model(input_j=rotor,com=(com,0.))
    xml=xml[:xml.index("<keyframe>")]+"</mujoco>"
    half=gap*v.DEG/2
    for side in "LR":
        start=xml.index('<joint name="'+side+'W"')
        insert=xml.index('<inertial',start)
        end=xml.index('</body>',insert)
        hub=f"""<inertial mass=".000001" pos="0 0 0" diaginertia="1e-8 1e-8 1e-8"/>
          <body name="{side}rim">
           <joint name="{side}play" limited="true" range="{-half} {half}"
            damping="0.0001" solreflimit=".001 .95" solimplimit=".98 .999 .0001"/>"""
        xml=xml[:insert]+hub+xml[insert:end]+"</body>"+xml[end:]
    p=v.mj.MjModel.from_xml_string(xml)
    d=v.mj.MjData(p)
    _,base=v.start(pitch=pitch*v.DEG)
    d.qpos[:7]=base.qpos[:7]
    for side in "LR":
        for suffix in ("A","Ak","E","Ek"):
            d.joint(side+suffix).qpos[:]=base.joint(side+suffix).qpos
    v.mj.mj_forward(p,d)
    return p,d

def trial(lib, wheel=.16, hip=.15, pitch=1., lag=.006, delay=2,
          rotor=0., push=0., seconds=8, noise=0., gap=0., running=None,
          com=0., gyro_bias=0., push_ticks=(400,450), yaw_trace=None):
    p,d=geared(pitch,rotor,gap,com)
    wh=[]
    for joint in ("LA","LE","RA","RE","LW","RW"):
        idx=p.joint(joint).dofadr[0]
        if joint.endswith("W"): wh.append(idx)
        p.dof_frictionloss[idx]=wheel if joint.endswith("W") else hip
        p.dof_solref[idx,0]=.002
        p.dof_solimp[idx,:2]=.999
    s,out,data=v.sample(d),v.Vec(),v.Vec()
    lib.set_acc.argtypes=[v.F]*3
    lib.status_text.restype=ct.c_char_p
    for k in range(451):
        state=lib.run_tick(s,out,192 if k<450 else 1792,0,45)
    assert state==v.ENABLING
    effort=np.zeros(6)
    queue=deque(effort.copy() for _ in range(delay))
    alpha=1-np.exp(-v.DT/lag)
    prev=d.qvel[:3].copy()
    rows=[]
    rng=np.random.default_rng(318)
    for k in range(500*seconds):
        s=v.sample(d)
        acc=(d.qvel[:3]-prev)/v.DT
        prev=d.qvel[:3].copy()
        acc[2]+=9.81
        lib.set_acc(*(d.xmat[1].reshape(3,3).T@acc/9.81))
        s[15]+=gyro_bias
        if noise:
            for j,err in enumerate(rng.normal(size=3)):
                s[14+j]+=noise*err
        state=lib.run_tick(s,out,1792,0,45)
        if state!=v.HOLD:
            break
        if yaw_trace is not None:
            yaw_trace.append(np.arctan2(d.xmat[1,3],d.xmat[1,0])/v.DEG)
        lib.motion_trace(data)
        rows.append((k*v.DT,d.qpos[0]*1000,data[0]*1000,data[1]*1000,
                     np.arcsin(-d.xmat[1,6])/v.DEG,data[2]/v.DEG,
                     data[3]*1000,data[4]*1000,out[2]*1000,out[5]*1000,s[8],s[11],
                     s[8]+(d.joint("Lplay").qvel[0] if gap else 0.),
                     s[11]+(d.joint("Rplay").qvel[0] if gap else 0.)))
        queue.append(np.array(out))
        effort+=alpha*(queue.popleft()-effort)
        # Directional breakaway approximates the bench data. Running
        # drag and its velocity dependence are hypotheses for this sweep.
        if running is not None:
            for j,idx in enumerate(wh):
                ratio=(1.2 if effort[2]>0 else .70) if j==0 else (1. if effort[5]>0 else 1.06)
                p.dof_frictionloss[idx]=running+(wheel*ratio-running)*np.exp(-(d.qvel[idx]/.24)**2)
        d.ctrl[:]=effort/p.actuator_gear[:,0]
        d.xfrc_applied[1,2]=3.15*9.81*max(0.,min(1.,(17-k)/10))
        d.xfrc_applied[1,0]=push if push_ticks[0]<=k<push_ticks[1] else 0.
        v.mj.mj_step(p,d,nstep=4)
    reason=lib.status_text().decode()
    if state==v.HOLD:
        assert lib.run_tick(s,out,192,0,45)==v.TRIPPED and not any(out)
    for _ in range(3):
        if lib.run_tick(s,out,192,0,45)==v.MONITOR: break
    assert not any(out)
    assert lib.off_status()==63
    return np.array(rows),reason

def stats(data):
    tail=data[-2000:]
    T=tail[:,8:10]
    W=tail[:,10:14]
    # RMS of torque changes, speed residual vs a centered 41-sample mean.
    diff=np.sqrt(np.mean(np.diff(T,axis=0)**2,axis=0))
    ac=W[20:-20]-np.array([np.convolve(w,np.ones(41)/41,mode='valid') for w in W.T]).T
    return np.r_[np.ptp(tail[:,1]),np.ptp(tail[:,4]),diff,
                 np.sqrt(np.mean(ac**2,axis=0)),
                 np.sum(np.abs(np.diff(T,axis=0))>300,axis=0)]

CASES=[dict(noise=.004,wheel=.28,rotor=j,gap=g,running=r,pitch=ph,delay=delay) for g,j,r,ph,delay in [
    (0,5e-6,.09,1,2),
    (.25,5e-6,.09,1,2),
    (.5,1e-5,.07,-1,2),
    (1.,5e-6,.09,1,2),
    (1.,1.5e-5,.09,1,2),
    (2.,5e-6,.09,1,2),
    (2.,1.5e-5,.09,1,2),
    (1.,1e-5,.12,-2,3),
    (.75,1.2e-5,.08,3,1),
    (.5,1.5e-5,.11,-3,4)]]

def compare(rev,cases):
    metrics=[]
    with tempfile.TemporaryDirectory() as folder:
        v.build(folder,fixed=True,revision=rev)
        lib=ct.CDLL(str(Path(folder)/"test.dll"))
        try:
            for opts in cases:
                d,why=trial(lib,**opts)
                assert len(d)==4000 and why=="STAND", (rev,opts,len(d),why)
                metrics.append(stats(d))
        finally:
            if os.name=="nt":
                import _ctypes
                _ctypes.FreeLibrary(lib._handle)

    return np.array(metrics)

PUSH_CASES=[dict(CASES[i],push=force) for i in (0,3,6,9) for force in (-4.,4.)]


def main():
    import argparse
    parser=argparse.ArgumentParser()
    parser.add_argument("--push",action="store_true",help="apply +/-4 N for 100 ms")
    args=parser.parse_args()
    results={}
    for rev in (22,26,27):
        rows=compare(rev,PUSH_CASES if args.push else CASES)
        results[rev]=rows.mean(axis=0)
        print("R",rev,"x_mm pp_deg step_L/R_mNm hub_L/R_rad_s tire_L/R_rad_s jumps_L/R")
        for n,row in enumerate(rows):
            print(n+1,*row.round(3))
        print("mean",*results[rev].round(3))
    for rev in (22,26):
        assert results[27][2]<results[rev][2]
        assert results[27][4]<results[rev][4]
        assert results[27][6]<results[rev][6]
        assert results[27][0]<results[rev][0]

if __name__=="__main__":
    main()
