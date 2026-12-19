"""R9/R10/R11/R12 contact regression with wheel resistance and accelerometer feedback.
Uses the production C firmware via the board mock. No hardware access.
"""
from collections import deque
import ctypes as ct
import math
import os
from pathlib import Path
import tempfile

import numpy as np
import verify as v


def trial(lib, wheel=.03, hip=.15, com=0., pitch=2., lag=.006, delay=2,
          rotor=0., push=0., scale=1., bias=0., ideal=False, seconds=16, supported=True):
    p,d=v.start(pitch=pitch*v.DEG, com=(com,0.), input_j=rotor)
    for joint in ("LA","LE","RA","RE","LW","RW"):
        idx=p.joint(joint).dofadr[0]
        p.dof_frictionloss[idx]=wheel if joint.endswith("W") else hip
        p.dof_solref[idx,0]=.002
        p.dof_solimp[idx,:2]=.999

    s,out,data=v.sample(d),v.Vec(),v.Vec()
    lib.set_acc.argtypes=[v.F]*3
    lib.status_text.restype=ct.c_char_p
    for k in range(451):
        state=lib.run_tick(s,out,192 if k<450 else 1792,0,15)
    assert state==v.ENABLING
    effort=np.zeros(6)
    queue=deque(effort.copy() for _ in range(delay))
    factor=np.array([1.,1.,scale]*2)
    alpha=1-math.exp(-v.DT/lag)
    prev=d.qvel[:3].copy()
    rows=[]
    for k in range(500*seconds):
        s=v.sample(d)
        # Specific force at the chassis origin in units of g. The gyro
        # uses body coordinates. No ground-truth pitch updates during HOLD.
        if not ideal:
            acc=(d.qvel[:3]-prev)/v.DT
            prev=d.qvel[:3].copy()
            acc[2]+=9.81
            lib.set_acc(*(d.xmat[1].reshape(3,3).T@acc/9.81))
            s[15]+=bias
        state=lib.run_tick(s,out,1792,0,15)
        if state!=v.HOLD:
            break
        lib.motion_trace(data)
        if k%5==0:
            rows.append((k*v.DT,d.qpos[0]*1000,data[0]*1000,data[1]*1000,
                         math.asin(-d.xmat[1,6])/v.DEG,data[2]/v.DEG,
                         data[3]*1000,data[4]*1000,out[2]*1000,out[5]*1000))
        queue.append(np.array(out))
        effort+=alpha*(queue.popleft()*factor-effort)
        d.ctrl[:]=effort/p.actuator_gear[:,0]
        # A fixture supports the chassis through the torque ramp, then
        # withdraws. Without support an unpowered model starts in free fall.
        d.xfrc_applied[1,2]=supported*3.15*9.81*max(0.,min(1.,(17-k)/10))
        d.xfrc_applied[1,0]=push if 400<=k<450 else 0.
        v.mj.mj_step(p,d,nstep=4)

    reason=lib.status_text().decode()
    if state==v.HOLD:
        assert lib.run_tick(s,out,192,0,15)==v.TRIPPED and not any(out)
    for _ in range(3):
        if lib.run_tick(s,out,192,0,15)==v.MONITOR: break
    assert not any(out)
    assert lib.off_status()==63
    if hasattr(lib,"next_motion") and len(rows)>=1000 and reason=="STAND":
        lib.next_motion.restype=ct.c_char_p
        for ms in range((seconds-10)*1000,seconds*1000,40):
            record=lib.next_motion().strip().split(b",")
            assert (record[0],len(record)) in ((b"R10",15),(b"R11",20),(b"R12",20)) and int(record[1])==ms
        assert not lib.next_motion()
    return np.array(rows),reason


CASES={
    "ideal":dict(ideal=True,hip=0.,wheel=0.),
    "no-hub-loss":dict(wheel=0.),
    "ideal-pitch":dict(ideal=True),
    "nominal":{},
    "reverse":dict(pitch=-2.),
    "high-friction":dict(wheel=.06),
    "low-friction":dict(wheel=.01,hip=.05,scale=1.4),
    "forward-com":dict(com=.003,delay=4,rotor=.00001),
    "rear-com":dict(com=-.003,pitch=-2.,delay=4,rotor=.00001),
    "slow-hub":dict(scale=.65,hip=.1,wheel=.02,lag=.009),
    "push":dict(push=4.,delay=4,rotor=.00001,hip=.1),
    "gyro-offset":dict(bias=.001),
}


def main():
    results={}
    print("Case/version, status, chassis x p-p mm per 4s, final x mm, max abs pitch deg")
    for version in (9,10,11,12):
        with tempfile.TemporaryDirectory() as folder:
            v.build(folder,fixed=True,replay_r9=version==9,replay_r10=version==10,replay_r11=version==11)
            lib=ct.CDLL(str(Path(folder)/"test.dll"))
            try:
                drop,why=trial(lib,supported=False)
                assert why=="IMU" and len(drop)==1
                print("No support at t=0: IMU trip, disabled 6/6")
                for name,args in CASES.items():
                    data,reason=trial(lib,**args)
                    spans=[round(np.ptp(data[i:i+400,1]),1) for i in range(0,len(data),400)]
                    print(name,f"R{version}",reason,
                          "/".join(map(str,spans)),round(float(data[-1,1]),1),
                          round(float(max(abs(data[:,4]))),2),flush=True)
                    results[name,version]=data,reason,spans
                if version>=10:
                    # Measured R10 Y bias persisted after the robot stopped moving.
                    data,reason=trial(lib,bias=-.02372345,seconds=24)
                    assert len(data)==2400 and reason=="STAND"
                    err=float(np.mean(abs(data[-400:,4]-data[-400:,5])))
                    pp=float(np.ptp(data[-600:,1]))
                    print(f"R{version} field bias, last 4s pitch MAE {err:.3f} deg,"
                          f" last 6s p-p {pp:.1f} mm, end {data[-1,1]:.1f} mm")
                    if version>=11:
                        assert err<.2 and pp<30 and abs(data[-1,1])<20
                    else:
                        assert err>4.
            finally:
                if os.name=="nt":
                    import _ctypes
                    _ctypes.FreeLibrary(lib._handle)
    for name in CASES:
        data,reason,spans=results[name,12]
        assert reason=="STAND" and len(data)==1600, name
        assert np.isfinite(data).all() and max(abs(data[:,4]))<6, name
        assert max(abs(data[:,6]))<=60.01 and max(abs(data[:,7]))<=100.01
        assert spans[-1]<40 and max(abs(data[-400:,1]))<40, name
    assert results["nominal",9][2][-1]>150
    assert results["nominal",12][2][-1]<20
    print("PASS: R12",len(CASES),"x 16 s plus R9/R10 comparison and field bias")


if __name__=="__main__":
    main()
