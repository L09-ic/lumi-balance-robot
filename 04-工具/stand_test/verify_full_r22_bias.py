"""R21 offline A/B: SBUS firmware replay with independent MuJoCo body motion.
No device I/O. Run from the repository with wheel_sim's Python. All cases
use the same plant and original 0.1 N low-load criterion. Failures preserved.
"""
import argparse
import csv
import math
import tempfile
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor
from collections import deque
import numpy as np
import verify_full_terrain as sim

HOST=sim.host
MJ=sim.mj
PLANT=sim.plant
DT=.002
IDLE=(992,992,992)
FWD=(1255,992,992)
BACK=(729,992,992)

def cases(quick=False):
    # name, group, events, seconds, drag, centre offset, gyro bias, pulse
    result=[]
    for turn in (172,1811):
        for drag in (0,1):
            result.append((f"spin_{turn}_{drag}","yaw",{2400:(992,992,turn),7400:IDLE},24,drag,0,0,None))
            if not quick:
                result += [(f"reverse_turn_{turn}_{drag}","yaw",{2400:(992,992,turn),5400:(992,992,1983-turn),8400:IDLE},26,drag,0,0,None),
                           (f"creep_turn_{turn}_{drag}","yaw",{2400:(1178,992,turn),7400:IDLE},28,drag,0,0,None)]
    if quick: return result
    for turn in (172,1811):
        for drag in (0,1):
            result.append((f"long_spin_{turn}_{drag}","yaw",{2400:(992,992,turn),14400:IDLE},40,drag,0,0,None))
            for raw in (1650,334):
                result.append((f"driving_turn_{raw}_{turn}_{drag}","yaw",{2400:(raw,992,992),6400:(raw,992,turn),9400:IDLE},34,drag,0,0,None))
    for drag in (0,1):
        for prefix,ev,stop in (
           ("never",{},2400),("forward",{2400:FWD,5400:IDLE},7400),
           ("reverse",{2400:BACK,5400:IDLE},7400),
           ("after_yaw",{2400:(992,992,172),5400:IDLE},7400),
           ("after_push",{},7400)):
            for offset,bias in ((0,0),(12,0),(-12,0),(0,.012),(0,-.012),(12,.012),(-12,-.012)):
                pulse=(5400,50,0,1.0) if prefix=="after_push" else None
                result.append((f"park_{prefix}_{drag}_{offset}_{bias:+.3f}","park",ev,stop/500+60,drag,offset,bias,pulse))
    for drive in (0,1):
        for axis in (0,1):
            for sign in (-1,1):
                for impulse in (.5,1.0,2.0,3.0,4.0):
                    ev={2400:FWD} if drive else {}
                    result.append((f"push_{drive}_{axis}_{sign}_{impulse}","push",ev,18,0,0,0,(4500,50,axis,sign*impulse)))
    return result

def extended_cases():
    result=[]
    for drive in (0,1):
        for axis in (0,1):
            for sign in (-1,1):
                for impulse in (2.5,3.5,4.0):
                    for duration in (40,75):
                        result.append((f"adj_{drive}_{axis}_{sign}_{impulse}_{duration}","push",{2400:FWD} if drive else {},18,0,0,0,(4500,duration,axis,sign*impulse)))
    for raw in (172,1811):
        for drag in (0,1):
            for turn in (992,172,1811):
                ev={2400:(raw,992,turn),7400:IDLE,7600:(1983-raw,992,992),9100:IDLE}
                result.append((f"brake_{raw}_{drag}_{turn}","brake",ev,30,drag,0,0,None))
    for ch in (2,4):
        for off in (-61,-60,-59,59,60,61):
            raw=(992+off,992,992) if ch==2 else (992,992,992+off)
            result.append((f"edge_{ch}_{off}","edge",{2400:raw,7400:IDLE},24,0,0,0,None))
    for drag in (0,1):
        for off in (-60,60):
            result.append((f"jitter_{drag}_{off}","edge",{},24,drag,off,0,None))
    for c in cases():
        if c[1]=="park": result.append((c[0]+"_long",c[1],c[2],c[3]+10,*c[4:]))
    for drag in (0,1):
        for name,inj in (("common_pos",(.04,.04,0)),("common_neg",(-.04,-.04,0)),("diff_pos",(.04,-.04,0)),("diff_neg",(-.04,.04,0)),("pitch_pos",(0,0,.005)),("pitch_neg",(0,0,-.005)),("combo_pos",(.04,-.04,.005)),("combo_neg",(-.04,.04,-.005))):
            result.append((f"coherent_{drag}_{name}","bias",{},82,drag,0,0,None,inj))
    return result
def instrumented_build(work):
    dll=HOST.build_full(work)
    stage=dll.parent
    p=stage/"balance.c"
    x=p.read_text(encoding="utf-8")
    x="static float r22_pre[6], r22_pred[6], r22_base[6];\nstatic int r22_gate, r22_valid;\n"+x
    marker="    /* R21 candidate:"
    assert marker in x
    x=x.replace(marker,"    for (i=0;i<N;i++) r22_base[i]=out[i];\n"+marker)
    marker="        for (i=0;i<N;i++) {\n            float sign,q,dq,predict;"
    assert marker in x
    x=x.replace(marker,"        r22_gate=1;\n"+marker)
    marker="    for (i=0;i<N;i++) {\n        cap=(i%3==2)?WHEEL_CAP:JOINT_CAP;"
    assert marker in x
    x=x.replace(marker,"    r22_valid=1;\n    for (i=0;i<N;i++) { r22_pre[i]=out[i]; r22_pred[i]=out[i]-r22_base[i]; }\n"+marker)
    p.write_text(x,encoding="utf-8")
    p=stage/"replay_full.c"
    x=p.read_text(encoding="utf-8")
    x=x.replace("h_cmd_frames = 0;", "h_cmd_frames = 0; r22_valid=0; r22_gate=0;")
    x+="""\nint r22_frames(void) { return h_cmd_frames; }
int r22_valid_calc(void) { return r22_valid; }
int r22_gate_active(void) { return r22_gate; }
float r22_pre_cap(int i) { return r22_pre[i]; }
float r22_pred_delta(int i) { return r22_pred[i]; }
int r22_anchor(void) { return bal.stop_anchor; }
"""
    p.write_text(x,encoding="utf-8")
    defines=list(HOST.FULL_DEFINES)+[f"-DFIXED_R{rev}" for rev in (31,32,33,35,36,37,38,39,40,41)]
    HOST.run_gcc(HOST.find_gcc(),stage,["-std=c99","-Wall","-Wextra","-Werror","-O2","-shared",*defines,"-I.","replay_full.c","-o",dll.name,"-lm"])
    return dll

def trial(task):
    dll,label,case,outdir,diagnostic=task
    name,group,events,seconds,drag,offset,bias,pulse,*extra=case
    injection=extra[0] if extra else (0,0,0)
    p=MJ.MjModel.from_xml_string(PLANT.model(mu=.7))
    if drag:
        for j in ("LA","LE","LW","RA","RE","RW"):
            i=p.joint(j).dofadr[0]
            p.dof_frictionloss[i]=.28 if j.endswith("W") else .15
            p.dof_solref[i,0]=.002
            p.dof_solimp[i,:2]=.999
    d=MJ.MjData(p)
    _,start=PLANT.start(length=.150)
    d.qpos[:]=start.qpos
    MJ.mj_forward(p,d)
    rows=[]
    reason=""
    fault_time=None
    last_new=0

    with tempfile.TemporaryDirectory(dir=HOST.TMP_ROOT if hasattr(HOST,"TMP_ROOT") else outdir) as tmp:
        ctx=HOST.Context(Path(tmp),dll,None,None,None,None)
        try:
            lib=ctx.fresh_full()
            out=HOST.Vec()
            s=HOST.Sample(*sim.plant_sample(d))
            for _ in range(150): state=lib.run_tick(s,out,HOST.LOW,0,HOST.ERR)
            assert state==HOST.READY
            assert lib.run_tick(s,out,HOST.HIGH,0,HOST.ERR)==HOST.ENABLING
            delay=deque([np.zeros(6),np.zeros(6)])
            effort=np.zeros(6)
            stops=PLANT.StopMonitor(p)
            previous_velocity=d.qvel[:3].copy()
            lib.inject_acc.argtypes=[HOST.F]*3
            lib.estimated_roll.restype=lib.estimated_pitch.restype=HOST.F
            for fn in (lib.r22_pre_cap,lib.r22_pred_delta): fn.restype=HOST.F; fn.argtypes=[__import__("ctypes").c_int]
            tires=[p.geom(side+"tire").id for side in "LR"]
            buf=np.empty(6)
            joint=PLANT.JOINT["output_limit_Nm"]
            caps=np.array([joint,joint,PLANT.WHEEL_CAP]*2)
            raw=IDLE
            last_tol=0
            for k in range(round(seconds*500)):
                if k in events: raw=events[k]
                jitter=round(5*math.sin(k*.21)) if offset else 0
                ch2=raw[0]+offset+jitter if raw[0]==992 else raw[0]
                ch4=raw[2]+offset-jitter if raw[2]==992 else raw[2]
                for ch,value in zip((2,3,4),(ch2,raw[1],ch4)): lib.rc_set(ch,value)
                a=sim.plant_sample(d)
                acc=(d.qvel[:3]-previous_velocity)/DT
                previous_velocity[:]=d.qvel[:3]
                acc[2]+=9.81
                g=d.xmat[1].reshape(3,3).T@acc/9.81
                lib.inject_acc(*(g if k>=100 else [0.,0.,1.]))
                sensed=list(a)
                # A coherent encoder rate error integrates into wheel angle as well.
                elapsed=max(0,k-2500)*DT
                if k>=2500:
                    sensed[8]+=injection[0]; sensed[11]+=injection[1]
                    sensed[2]+=injection[0]*elapsed; sensed[5]+=injection[1]*elapsed
                if injection[2] and k>=2500:
                    angle=injection[2]; lib.inject_acc(g[0]*math.cos(angle)+g[2]*math.sin(angle),g[1],g[2]*math.cos(angle)-g[0]*math.sin(angle))
                sensed[15]+=bias  # pitch angular-rate offset, rad/s
                state=lib.run_tick(HOST.Sample(*sensed),out,HOST.HIGH,0,HOST.ERR)
                tol=lib.read_tolerant()
                fresh=lib.r22_frames()==6
                if fresh: last_new=k
                last_tol=tol
                delay.append(np.array(out))
                effort+=(1-math.exp(-DT/.006))*(delay.popleft()-effort)
                if drag:
                    for j,ratio in (("LW",1.2 if effort[2]>0 else .70),("RW",1.0 if effort[5]>0 else 1.06)):
                        idx=p.joint(j).dofadr[0]
                        p.dof_frictionloss[idx]=.09+(.28*ratio-.09)*math.exp(-(d.qvel[idx]/.24)**2)
                cap=PLANT.available_torque(caps,np.array(a[6:12]),effort)
                d.ctrl[:]=np.clip(effort,-cap,cap)/p.actuator_gear[:,0]
                d.xfrc_applied[:]=0
                if pulse and pulse[0]<=k<pulse[0]+pulse[1]:
                    # Force at chassis COM in world coordinates; impulse=N*s.
                    d.xfrc_applied[1,pulse[2]]=pulse[3]/(pulse[1]*DT)
                low=0
                left_min=right_min=1e6
                low_flags=[]
                min_load=1e6
                body_contact=False
                for _ in range(4):
                    MJ.mj_step(p,d)
                    stops.sample(d)
                    if k>=100:
                        loads=[0.,0.]
                        for ci,c in enumerate(d.contact):
                            tire=c.geom[0] if c.geom[0] in tires else c.geom[1]
                            if tire not in tires:
                                body_contact=True
                                continue
                            MJ.mj_contactForce(p,d,ci,buf)
                            loads[tires.index(tire)]+=buf[0]
                        min_load=min(min_load,*loads)
                        left_min=min(left_min,loads[0]); right_min=min(right_min,loads[1])
                        low_flags.append(int(min(loads)<.1))
                        if min(loads)<.1: low+=.5
                hips=np.abs(np.degrees([a[i] for i in (0,1,3,4)]))
                margin=min(hips.min()-27.5,83.5-hips.max())
                heading=math.atan2(d.xmat[1,3],d.xmat[1,0])
                speed=float(d.qvel[0]*math.cos(heading)+d.qvel[1]*math.sin(heading))
                row=[k*DT,ch2,ch4,lib.read_target_speed(),lib.read_cmd_speed(),
                     lib.read_target_turn(),lib.read_cmd_turn(),lib.read_bal_speed(),
                     a[16],speed,d.qpos[0],d.qpos[1],heading,lib.read_bal_iref(),
                     lib.read_path(),lib.read_bal_trim(),lib.read_bal_compensation(),
                     math.degrees(a[12]),math.degrees(a[13]),a[15],a[14],margin,
                     low,min_load,lib.read_motion_used(),lib.read_hits(),lib.read_drops(),
                     lib.read_tolerant(),state,*list(out),*list(np.clip(effort,-cap,cap))]
                row.extend([*a[:6],*a[6:12],*g,lib.estimated_pitch(),lib.estimated_roll(),int(fresh),(k-last_new)*2,lib.read_shock_ticks(),lib.read_motion_active(),left_min,right_min,*([0]*4 if not low_flags else low_flags)])
                row.extend([lib.r22_frames(),lib.r22_valid_calc(),lib.r22_gate_active(),lib.r22_anchor(),*[lib.r22_pre_cap(i) if lib.r22_valid_calc() else float("nan") for i in range(6)],*[lib.r22_pred_delta(i) if lib.r22_valid_calc() else float("nan") for i in range(6)]])
                rows.append(row)
                if body_contact or stops.hits or margin<=0 or state!=HOST.HOLD or lib.read_tolerant() or lib.host_error_count() or max(abs(a[12]),abs(a[13]))>.35:
                    if not reason:
                        fault_time=k*DT
                        reason=f"body={body_contact} stops={stops.ms:.2f}ms margin={margin:.3f} state={state} tolerant={lib.read_tolerant()} host={lib.host_error_count()} why={lib.read_tolerant_why().decode(errors='replace')} pose={max(abs(a[12]),abs(a[13])):.3f}"
                    if not diagnostic or body_contact or stops.hits or max(abs(a[12]),abs(a[13]))>.55 or k*DT>fault_time+1.: break
        finally:
            ctx.unload()
    cols="t,ch2,ch4,target_speed,cmd_speed,target_turn,cmd_turn,enc_speed,yaw_rate,body_speed,x,y,yaw,iref,odom,trim,comp,pitch,roll,pitch_rate,roll_rate,hip_margin,low_ms,min_load,motion,impact,drop,tolerant,state,cmd_la,cmd_le,cmd_lw,cmd_ra,cmd_re,cmd_rw,plant_la,plant_le,plant_lw,plant_ra,plant_re,plant_rw,qa,qe,qw,ra,re,rw,dqa,dqe,dqw,dra,dre,drw,accx,accy,accz,est_pitch,est_roll,fresh_inferred,held_ms,shock_ticks,motion_active,left_min,right_min,low0,low1,low2,low3,tx_frames,calc_valid,pred_gate,anchor,pre_la,pre_le,pre_lw,pre_ra,pre_re,pre_rw,pred_la,pred_le,pred_lw,pred_ra,pred_re,pred_rw"
    r=np.asarray(rows)
    path=outdir/f"{label}_{name}.csv.gz"
    np.savetxt(path,r,delimiter=",",header=cols,comments="",fmt="%.7g")
    tail=r[-15000:]
    stop=r[max(0,len(r)-30000)]
    disp=(r[:,10]-stop[10])*math.cos(stop[12])+(r[:,11]-stop[11])*math.sin(stop[12])
    tail_disp=disp[-len(tail):]
    turn_end=max(events) if group=="yaw" else 7400
    motion=r[2400:min(len(r),turn_end)]
    steady=r[max(2400,min(len(r),turn_end)-1000):min(len(r),turn_end)]
    if len(steady)==0: steady=r[-1:]
    if len(motion)==0: motion=r[-1:]
    after=r[pulse[0]+pulse[1]:] if pulse else r[-1:]
    good=(abs(after[:,17])<2)&(abs(after[:,18])<2)&(abs(after[:,19])<.15)&(abs(after[:,20])<.15)
    recovery=after[np.flatnonzero(np.convolve(good.astype(int),np.ones(250,dtype=int),"valid")==250)[:1],0] if len(after)>=250 else []
    recovery_s=float(recovery[0]-(pulse[0]+pulse[1])*DT) if pulse and len(recovery) else ""
    first_response=""
    first_wheel=""
    first_hip=""
    if pulse and len(r)>pulse[0]:
        pre=r[pulse[0]-1,29:35]
        delta=r[pulse[0]:,29:35]-pre
        hits=np.flatnonzero(np.max(np.abs(delta),axis=1)>=.05)
        if len(hits):
            first_response=float(hits[0]*DT)
            first_wheel=float(.5*(delta[hits[0],2]+delta[hits[0],5]))
            first_hip=float(.5*((delta[hits[0],0]-delta[hits[0],1])-(delta[hits[0],3]-delta[hits[0],4])))
    reason=reason or ("low tire load >=10 ms" if group=="yaw" and r[:,22].sum()>=10 else "")
    if group=="yaw" and not reason and abs(np.mean(steady[:,5])-np.mean(steady[:,8]))>=.06:
        reason="steady yaw tracking error >=0.06 rad/s"
    if group=="push" and not reason and recovery_s=="":
        reason="no sustained attitude recovery"
    return dict(version=label,case=name,group=group,seconds=r[-1,0]+DT,
                yaw_target=float(np.mean(steady[:,5])),yaw_actual=float(np.mean(steady[:,8])),
                yaw_peak=float(np.max(abs(motion[:,8]))),low_ms=float(r[:,22].sum()),
                pitch_peak=float(np.max(abs(r[:,17]))),roll_peak=float(np.max(abs(r[:,18]))),
                hip_margin=float(r[:,21].min()),end_speed=float(r[-1,9]),
                tail_disp_m=float(tail_disp[-1]-tail_disp[0]),tail_speed_mps=float((tail_disp[-1]-tail_disp[0])/max(DT,tail[-1,0]-tail[0,0])),
                max_back_m=float(disp.min()),max_forward_m=float(disp.max()),total_disp_m=float(disp[-1]),
                odom_m=float(r[-1,14]-stop[14]),ref_m=float(r[-1,13]-stop[13]),
                recovery_s=recovery_s,impulse_Ns=pulse[3] if pulse else 0,pulse_axis=pulse[2] if pulse else "",pulse_start_s=pulse[0]*DT if pulse else "",pulse_end_s=(pulse[0]+pulse[1])*DT if pulse else "",first_response_s=first_response,first_wheel_delta_Nm=first_wheel,first_hip_diff_Nm=first_hip,failed=reason,
                fault_time_s=fault_time if fault_time is not None else "",trace=path.name)

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--baseline",type=Path,required=True)
    ap.add_argument("--candidate",type=Path,required=True)
    ap.add_argument("--out",type=Path,required=True)
    ap.add_argument("--extended",action="store_true")
    ap.add_argument("--diagnostic",action="store_true")
    ap.add_argument("--quick",action="store_true")
    ap.add_argument("--workers",type=int,default=6)
    ap.add_argument("--groups",default="yaw,park,push")
    ap.add_argument("--baseline-only",action="store_true")
    ap.add_argument("--candidate-only",action="store_true")
    args=ap.parse_args()
    args.out.mkdir(parents=True,exist_ok=False)
    tasks=[]
    for label,user in (("R21",args.baseline),("R22",args.candidate)):
        if args.baseline_only and label!="R21": continue
        if args.candidate_only and label!="R22": continue
        HOST.FULL_USER=user.resolve()
        dll=instrumented_build(args.out/label)
        tasks.extend((dll,label,c,args.out.resolve(),args.diagnostic) for c in (extended_cases() if args.extended else cases(args.quick)) if c[1] in args.groups.split(","))
    assert len({(t[1],t[2][0]) for t in tasks})==len(tasks), "duplicate case names"
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        rows=list(pool.map(trial,tasks))
    with (args.out/"summary.csv").open("w",newline="",encoding="utf-8-sig") as f:
        w=csv.DictWriter(f,fieldnames=rows[0]); w.writeheader(); w.writerows(rows)
    for row in rows:
        print(row,flush=True)
    print("Completed",len(rows),"cases, failed",sum(bool(row["failed"]) for row in rows),flush=True)

if __name__=="__main__": main()





