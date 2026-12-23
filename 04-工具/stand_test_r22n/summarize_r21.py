"""Post-process R21 raw closed-loop traces. No hardware I/O.
Parking displacement uses the independent physical body position and
the fixed heading at braking completion; wheel odometry is not truth.
"""
import argparse
import csv
import math
from pathlib import Path
import numpy as np

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("directory",type=Path)
    args=ap.parse_args()
    root=args.directory
    rows=[]
    with (root/"summary.csv").open(encoding="utf-8-sig") as f:
        for row in csv.DictReader(f):
            r=np.loadtxt(root/row["trace"],delimiter=",",skiprows=1,ndmin=2)
            if row["group"]=="park":
                release=10.8 if any(v in row["case"] for v in ("_forward_","_reverse_","_after_yaw_")) else 4.8
                if "_after_push_" in row["case"]: release=10.9
                # Select first genuine near-rest state after release. No
                # re-anchoring the measurement to hide physical creep.
                near=(r[:,0]>=release)&(abs(r[:,4])<1e-6)&(abs(r[:,6])<1e-6)&(abs(r[:,9])<.02)&(abs(r[:,8])<.08)
                hits=np.flatnonzero(near)
                if not len(hits):
                    row.update(park_stop_s="",park_last30_signed_m="",park_last30_avg_mps="",park_max_backward_m="",park_max_forward_m="",park_total_m="",park_odom_m="",park_ref_change_m="",park_coverage_s=0)
                else:
                    i=hits[0]
                    d=r[i:]
                    heading=r[i,12]
                    x=(d[:,10]-d[0,10])*math.cos(heading)+(d[:,11]-d[0,11])*math.sin(heading)
                    tail=x[-15000:]
                    sec=float(d[-1,0]-d[0,0])
                    row.update(park_stop_s=float(r[i,0]),park_last30_signed_m=float(tail[-1]-tail[0]) if len(tail)==15000 else "",park_last30_avg_mps=float((tail[-1]-tail[0])/29.998) if len(tail)==15000 else "",
                               park_max_backward_m=float(min(0,x.min())),park_max_forward_m=float(max(0,x.max())),
                               park_total_m=float(x[-1]),park_odom_m=float(d[-1,14]-d[0,14]),
                               park_ref_change_m=float(d[-1,13]-d[0,13]),park_coverage_s=sec)
            if row["group"]=="push":
                i=max(0,np.searchsorted(r[:,0],float(row["pulse_start_s"]))-1)
                d=r[i:]
                start=r[i]
                dx=d[:,10]-start[10]; dy=d[:,11]-start[11]
                # 2.0 N*m is the nominal R20/R21 joint cap. Count only
                # near-cap commands; lower driver/wheel limits differ.
                joint=d[:,[29,30,32,33]]
                wheel=d[:,[31,34]]
                row.update(push_dx_m=float(dx[-1]),push_dy_m=float(dy[-1]),push_peak_xy_m=float(np.hypot(dx,dy).max()),
                           post_pitch_peak=float(abs(d[:,17]).max()),post_roll_peak=float(abs(d[:,18]).max()),
                           joint_req_near_cap_ms=int(np.any(abs(joint)>=1.99,axis=1).sum())*2,
                           wheel_req_peak_Nm=float(abs(wheel).max()),
                           joint_plant_peak_Nm=float(abs(d[:,[35,36,38,39]]).max()),
                           wheel_plant_peak_Nm=float(abs(d[:,[37,40]]).max()),
                           tolerant_events=int(d[-1,27]),first_fault=row["failed"])
                rel=np.searchsorted(r[:,0],float(row["pulse_end_s"]))
                rate_col=19 if int(row["pulse_axis"])==0 else 20
                if rel<len(r):
                    first=r[max(i,rel-50):min(len(r),rel+25),rate_col]
                    dominant=float(first[np.argmax(abs(first))])
                    opposite=np.flatnonzero(r[rel:,rate_col]*np.sign(dominant)<-.05)
                    row.update(pulse_dominant_rate_rad_s=dominant,rate_reversal_s=float(opposite[0]*.002) if len(opposite) else "",final_rate_mean_abs=float(abs(r[-250:,rate_col]).mean()))
                if row.get("recovery_s"):
                    k=np.searchsorted(r[:,0],float(row["pulse_end_s"])+float(row["recovery_s"]))
                    if k<len(r):
                        row.update(body_speed_at_attitude_recovery=float(r[k,9]),pitch_rate_at_recovery=float(r[k,19]),roll_rate_at_recovery=float(r[k,20]))
            rows.append(row)
    cols=list(dict.fromkeys(k for row in rows for k in row))
    with (root/"postmetrics.csv").open("w",encoding="utf-8-sig",newline="") as f:
        writer=csv.DictWriter(f,fieldnames=cols)
        writer.writeheader();writer.writerows(rows)
    print("postmetrics",len(rows),"rows")
if __name__=="__main__": main()


