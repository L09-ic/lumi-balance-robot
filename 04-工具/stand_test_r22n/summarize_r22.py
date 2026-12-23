"""R22 independent trace analysis (fixed thresholds, no hardware)."""
import argparse,csv,gzip,math
from pathlib import Path
import numpy as np
DT=.002
# R21 previous last-30 displacement bound 3.565 mm. Predeclared
# conservative sustained drift: >10 mm signed last 30 s plus each
# consecutive 10 s segment >2 mm in same direction.
def drift_status(x):
    d=np.diff(x[[0,5000,10000,15000]])
    return ("backward" if sum(d)<-.010 and np.all(d<-.002) else
            "forward" if sum(d)>.010 and np.all(d>.002) else "no_sustained_drift"),d
def selftest():
    s=np.arange(15001)*DT
    assert drift_status(-.001*s)[0]=="backward"
    assert drift_status(.001*s)[0]=="forward"
    assert drift_status(.002*np.sin(s))[0]=="no_sustained_drift"
    assert drift_status(np.where(s<10,-.002*s,-.020))[0]=="no_sustained_drift"
def load(p):
    with gzip.open(p,"rt") as g: cols=g.readline().strip().split(",")
    arr=np.loadtxt(p,delimiter=",",skiprows=1,ndmin=2)
    return arr,{name:i for i,name in enumerate(cols)}
def first_window(mask,n=250):
    if len(mask)<n:return None
    hits=np.flatnonzero(np.convolve(mask.astype(np.int32),np.ones(n,dtype=np.int32),"valid")==n)
    return int(hits[0]+n-1) if len(hits) else None
def longest(mask):
    q=np.flatnonzero(np.diff(np.r_[False,mask,False]))
    return max(q[1::2]-q[::2],default=0)
def analyze(row,folder,refdir):
    a,c=load(folder/row["trace"])
    x=lambda name:a[:,c[name]]
    result=dict(row)
    t=x("t")
    for label in ("low0","low1","low2","low3"):
        if label not in c:break
    else:
        flags=a[:,[c[f"low{i}"] for i in range(4)]].reshape(-1)>0
        result["low_longest_ms"]=longest(flags)*.5
        # Confirm stage of loss, for all target-on/transition cases.
        for phase,mask in (("ramp",t<7.0),("steady",(t>=7)&(t<14.8)),("after",t>=14.8)):
            result["low_"+phase+"_ms"]=float(x("low_ms")[mask].sum())
    if "tx_frames" in c:
        result.update(no_new_frame_ms=int(np.sum((x("state")==3)&(x("tx_frames")==0)))*2,
                      max_held_ms=float(x("held_ms").max()),
                      pred_active_ms=int(np.sum(x("pred_gate")!=0))*2,
                      pred_applied_ms=int(np.sum(np.nanmax(np.abs(np.nan_to_num(a[:,[c["pred_"+j] for j in ("la","le","lw","ra","re","rw")]])),axis=1)>1e-5))*2,
                      pred_at_high_speed_ms=int(np.sum((np.abs(x("body_speed"))>=1.2)&(np.max(np.abs(np.nan_to_num(a[:,[c["pred_"+j] for j in ("la","le","lw","ra","re","rw")]])),axis=1)>1e-5)))*2,
                      pred_at_high_yaw_ms=int(np.sum((np.abs(x("yaw_rate"))>=.15)&(np.max(np.abs(np.nan_to_num(a[:,[c["pred_"+j] for j in ("la","le","lw","ra","re","rw")]])),axis=1)>1e-5)))*2)
        result["feedback_age_ms_nominal"]=0 # replay injects fresh feedback each tick; HW age unavailable
        result["peak_raw_acc_g"]=float(np.max(np.linalg.norm(a[:,[c[k] for k in ("accx","accy","accz")]],axis=1)))
        result["min_raw_acc_g"]=float(np.min(np.linalg.norm(a[:,[c[k] for k in ("accx","accy","accz")]],axis=1)))
    group=row["group"]; name=row["case"]
    if group in ("park","bias","brake"):
        release=10.8 if any(v in name for v in ("_forward_","_reverse_","_after_yaw_")) else 4.8
        if "_after_push_" in name: release=10.9
        if group=="bias":release=5.0
        if group=="brake":release=18.2 # final centered stick after immediate reversal
        i=int(np.searchsorted(t,release))
        near=(np.abs(x("cmd_speed"))<1e-6)&(np.abs(x("cmd_turn"))<1e-6)&(np.abs(x("body_speed"))<.02)&(np.abs(x("yaw_rate"))<.08)
        k=first_window(near[i:])
        if k is None:result.update(park_status="no_stop_window",coverage_s=0)
        else:
            k+=i
            hx,hy=math.cos(x("yaw")[k]),math.sin(x("yaw")[k])
            xx=(x("x")-x("x")[k])*hx+(x("y")-x("y")[k])*hy
            before=xx[i:k+1]-xx[i]
            result.update(stop_time_s=float(t[k]),stop_delay_s=float(t[k]-release),braking_signed_m=float(before[-1]),braking_peak_abs_m=float(np.max(abs(before))),braking_swing_m=float(np.ptp(before)),coverage_s=float(t[-1]-t[k]),
                          park_total_m=float(xx[-1]),park_max_forward_m=float(max(0,xx[k:].max())),park_max_backward_m=float(min(0,xx[k:].min())),
                          odom_change_m=float(x("odom")[-1]-x("odom")[k]),ref_change_m=float(x("iref")[-1]-x("iref")[k]),mean_enc_speed=float(x("enc_speed")[k:].mean()),mean_actual_speed=float(x("body_speed")[k:].mean()))
            if len(t)-k<30001:result["park_status"]="insufficient_60s"
            else:
                tail=xx[k+15000:k+30001]
                status,d=drift_status(tail)
                result.update(park_status=status,park_last30_signed_m=float(np.sum(d)),park_last30_mps=float(np.sum(d)/30),last10_1_m=float(d[0]),last10_2_m=float(d[1]),last10_3_m=float(d[2]))
    if group in ("brake","high"):
        release=14.8 if group=="brake" else (17.0 if name.endswith("threshold") else 16.8)
        i=np.searchsorted(t,release)
        if i<len(t):
            speed=x("body_speed"); direction=1 if speed[i]>=0 else -1
            # signed path along moving heading, not fixed world x
            paths=np.r_[0.,np.cumsum(np.diff(x("x")[i:])*np.cos(x("yaw")[i:-1])+np.diff(x("y")[i:])*np.sin(x("yaw")[i:-1]))]*direction
            result.update(first_release_s=release,release_body_speed_mps=float(speed[i]),release_yaw_rate=float(x("yaw_rate")[i]),max_signed_braking_m=float(paths.max()),max_rollback_m=float(np.max(np.maximum.accumulate(paths)-paths)))
            crossing=np.flatnonzero(speed[i:]*direction<-.02)
            result["body_reverse_s_after_release"]=float(crossing[0]*DT) if len(crossing) else ""
            if group=="brake":
                reverse=np.searchsorted(t,15.2)
                if reverse<len(t):
                    target=x("target_speed")[reverse:]
                    m=np.flatnonzero(x("cmd_speed")[reverse:]*direction<-.02)
                    result["reverse_command_latency_s"]=float(m[0]*DT) if len(m) else ""
            cmd_speed=x("cmd_speed");cmd_turn=x("cmd_turn")
            result["high_actual_low_cmd_ms"]=int(np.sum((abs(speed)>=1.20)&(abs(cmd_speed)<1.20)))*2
            result["high_yaw_low_cmd_ms"]=int(np.sum((abs(x("yaw_rate"))>=.15)&(abs(cmd_turn)<.05)))*2
            if "pred_gate" in c:
                gate=x("pred_gate")
                result["predictor_gate_transitions"]=int(np.sum(np.diff(gate)!=0))
                result["max_abs_pred_Nm"]=float(np.max(abs(np.nan_to_num(a[:,[c["pred_"+j] for j in ("la","le","lw","ra","re","rw")]]))))
    if group=="bias" and len(t)>30000:
        # Additional diagnostic only, if no qualified stop window.
        k=len(t)-15001; heading=x("yaw")[k]
        xx=(x("x")[k:]-x("x")[k])*math.cos(heading)+(x("y")[k:]-x("y")[k])*math.sin(heading)
        st,seg=drift_status(xx)
        result.update(fixed_tail_diagnostic=st,fixed_tail_signed_m=float(seg.sum()),fixed_tail_1_m=float(seg[0]),fixed_tail_2_m=float(seg[1]),fixed_tail_3_m=float(seg[2]))
    if group=="edge":
        i=np.searchsorted(t,4.8);k=np.searchsorted(t,14.8)
        result.update(target_speed_min=float(x("target_speed")[i:k].min()),target_speed_max=float(x("target_speed")[i:k].max()),target_turn_min=float(x("target_turn")[i:k].min()),target_turn_max=float(x("target_turn")[i:k].max()))
    if group=="push":
        start=float(row["pulse_start_s"]); end=float(row["pulse_end_s"])
        i=np.searchsorted(t,start); e=np.searchsorted(t,end)
        axis=int(row["pulse_axis"]); rate=x("pitch_rate" if axis==0 else "roll_rate")
        angle=x("pitch" if axis==0 else "roll")
        pre=rate[i-1] if i else 0.
        result.update(post_pitch_peak=float(np.max(np.abs(x("pitch")[i:]))),post_roll_peak=float(np.max(np.abs(x("roll")[i:]))),
                      push_dx_m=float(x("x")[-1]-x("x")[i-1]),push_dy_m=float(x("y")[-1]-x("y")[i-1]),
                      joint_near_cap_ms=int(np.any(np.abs(a[i:,[29,30,32,33]])>=1.99,axis=1).sum())*2,
                      wheel_peak=float(abs(a[i:,[31,34]]).max()))
        if e<len(t):
            delta=rate[i:e]-pre; dominant=delta[np.argmax(abs(delta))]
            opposite=np.flatnonzero((rate[e:]-pre)*np.sign(dominant)<-.05)
            result["rate_reversal_s"]=float(opposite[0]*DT) if len(opposite) else ""
            # Physical evidence of corrective response: three ticks in which
            # absolute angular-rate deviation decreases while correcting
            # the angular excursion (rate directed toward reference angle).
            q=angle[e:]-angle[i-1];v=rate[e:]-pre
            mask=(q[1:]*v[1:]<0)&(abs(v[1:])<abs(v[:-1]))
            h=first_window(mask,3)
            result["directional_convergence_s"]=float((h+1)*DT) if h is not None else ""
        if refdir:
            drive=name.split("_")[1]; p=refdir/f'{row["version"]}_reference_{drive}.csv.gz'
            if p.exists():
                ref,_=load(p); n=min(len(ref),len(a))
                delta=np.max(abs(a[i:n,29:35]-ref[i:n,29:35]),axis=1)
                hits=np.flatnonzero(delta>=.05)
                result["command_divergence_from_no_push_s"]=float(hits[0]*DT) if len(hits) else ""
    return result
def main():
    selftest()
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument("dirs",nargs="+",type=Path);ap.add_argument("--ref",type=Path);args=ap.parse_args()
    for folder in args.dirs:
        with (folder/"summary.csv").open(encoding="utf-8-sig") as f: rows=[analyze(r,folder,args.ref) for r in csv.DictReader(f)]
        keys=list(dict.fromkeys(k for row in rows for k in row))
        with (folder/"r22_metrics.csv").open("w",encoding="utf-8-sig",newline="") as f:
            w=csv.DictWriter(f,fieldnames=keys);w.writeheader();w.writerows(rows)
        print(folder.name,len(rows),flush=True)
if __name__=="__main__": main()

