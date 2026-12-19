"""Run the live controller through cruise and full-stop manoeuvres without opening Qt."""
if __name__=='__main__':
    from runtime import use_project_env
    use_project_env()
import csv
import numpy as np
from interactive import Simulation, HEADER, SPEED_LIMIT
from plant import DT, JOINT, R, RPM, RATED, UNLOADED, HERE, available_torque

def measure(speed,extra=0.,turn=0.):
    s=Simulation()
    s.inertia=extra
    s.reset()
    s.target_v=speed
    brake=11.
    for i in range(round(21/DT)):
        if i==round(brake/DT):s.target_v=0.
        s.target_w=turn if 7.5<=i*DT<8.8 else 0.
        s.step()
        if s.error:break
    a=np.asarray(s.telemetry)
    z=dict(zip(HEADER.split(','),a.T,strict=True))
    t=z['s']
    v=z['v_mps']
    cruising=(t>=brake-1)&(t<brake)
    rpm=np.maximum(abs(z['left_output_rpm']),abs(z['right_output_rpm']))
    stopping=v[t>=brake]
    moving=np.flatnonzero(abs(stopping)>.05)
    distance=max(np.cumsum(stopping*np.sign(speed))*DT,default=0.)
    elapsed=(moving[-1]+1)*DT if moving.size else None
    mean=v[cruising].mean() if cruising.any() else None
    ok=(not s.error and not s.stops.hits and mean is not None and abs(mean-speed)<.04
        and max(rpm)<UNLOADED[2]*RPM and s.peak<20 and max(abs(v[-250:]))<.04
        and max(z['hip_peak_Nm'])<=JOINT['output_limit_Nm']+.000001 and s.unloaded_ms<=10)
    return dict(target=speed,input_J=extra,turn=turn,status=s.error or ('PASS' if ok else 'CHECK'),
        cruise_mps=mean,peak_mps=max(abs(v)),peak_rpm=max(rpm),peak_deg=s.peak,
        peak_hip_Nm=max(z['hip_peak_Nm']),peak_wheel_Nm=max(z['wheel_peak_Nm']),
        brake_m=distance,brake_s=elapsed,unloaded_ms=s.unloaded_ms,**s.stops.result())

if __name__=='__main__':
    s=Simulation()
    np.testing.assert_allclose(s.cap[[0,1,3,4]],5.2)
    np.testing.assert_allclose(available_torque(s.cap,RATED,s.cap),s.cap)
    np.testing.assert_allclose(available_torque(s.cap,UNLOADED,s.cap),0.)
    assert SPEED_LIMIT<=RATED[2]*R<UNLOADED[2]*R
    trials=[(.35,), (2.,), (SPEED_LIMIT,), (-SPEED_LIMIT,), (SPEED_LIMIT,1e-5),
            (SPEED_LIMIT,2e-5), (SPEED_LIMIT,0.,.2), (SPEED_LIMIT,0.,.4), (SPEED_LIMIT,0.,1.)]
    results=[]
    for args in trials:
        row=measure(*args)
        print(args,row['status'],row['cruise_mps'],row['peak_rpm'],row['brake_m'],row['unloaded_ms'],flush=True)
        results.append(row)
    with (HERE/'results'/'live_speed.csv').open('w',newline='',encoding='utf8') as f:
        writer=csv.DictWriter(f,fieldnames=results[0])
        writer.writeheader()
        writer.writerows(results)
    assert all(r['status']=='PASS' for r in results[:4])
