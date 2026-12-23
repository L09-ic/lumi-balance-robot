from pathlib import Path
import csv,gzip, numpy as np
b=next(Path.cwd().glob('03-*/Full_Function_Demo/R22_Build'))/'validation'; src=b/'diagnostic_final_AB'; dst=b/'diagnostic_derived';dst.mkdir(exist_ok=False)
rows=[]
for row in csv.DictReader((src/'summary.csv').open(encoding='utf-8-sig')):
 p=src/row['trace']
 with gzip.open(p,'rt') as f: cols=f.readline().strip().split(',')
 c={k:i for i,k in enumerate(cols)}
 a=np.loadtxt(p,skiprows=1,delimiter=',')
 q=a[:,[c[k] for k in ('qa','qe','ra','re')]]; vel=a[:,[c[k] for k in ('dqa','dqe','dra','dre')]]; d=np.sign(q)*vel
 q=abs(q); g=np.linalg.norm(a[:,[c[k] for k in ('accx','accy','accz')]],axis=1)
 def margin(dt):
  p=np.degrees(q+d*dt); return np.minimum(np.min(p-27.5,axis=1),np.min(83.5-p,axis=1))
 m40=margin(.04);m60=margin(.06); raw_ok=(g>=.4)&(g<=2.5)&(a[:,c['accz']]>=.2)
 out=np.column_stack([a[:,0],m40,m60,g,raw_ok.astype(int),np.zeros(len(a)),a[:,c['tx_frames']],a[:,c['calc_valid']],a[:,c['held_ms']]])
 np.savetxt(dst/row['trace'],out,delimiter=',',header='t,pred_margin40_deg,pred_margin60_deg,acc_norm_g,raw_acc_valid,host_feedback_age_ms,tx_frames,calc_valid,held_ms',comments='',fmt='%.7g')
 ft=row['fault_time_s']
 if ft:
  i=np.searchsorted(a[:,0],float(ft)); row.update(first_g_norm=float(g[i]),first_acc_z=float(a[i,c['accz']]),first_raw_acc_valid=int(raw_ok[i]),first_pred40_deg=float(m40[i]),first_pred60_deg=float(m60[i]),post_observed_s=float(a[-1,0]-a[i,0]),post_frame_zero_ms=int(np.sum(a[i:,c['tx_frames']]==0))*2,post_max_hold_ms=float(a[i:,c['held_ms']].max()),post_fresh_ticks=int(np.sum(a[i:,c['tx_frames']]==6)))
 rows.append(row)
keys=list(dict.fromkeys(k for row in rows for k in row))
with (dst/'fault_summary.csv').open('w',encoding='utf-8-sig',newline='') as f:
 w=csv.DictWriter(f,fieldnames=keys);w.writeheader();w.writerows(rows)
print('derived',len(rows),'cases')

