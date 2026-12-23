"""R23 targeted offline tests. Uses the original R22 host/plant/fault criteria.
Run from the workspace root with wheel_sim/.venv Python. No serial or SWD.
"""
import argparse, csv, math
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor
import numpy as np
import verify_full_r22_detail as q

def scenarios(groups):
    for c in q.cases():
        if c[1] in groups: yield c,0,0
    for c in q.extended_cases():
        if 'adj' in groups and c[1]=='push': yield c,0,0
        if 'long' in groups and c[1]=='park': yield c,0,0
    if 'high' in groups:
        from verify_full_r22_highspeed import extended_cases
        for c in extended_cases(): yield c,0,0
    if 'hand' in groups:
        # Smaller pushes, at two pulse widths after a drive and release.
        for drag in (0,1):
            for ticks in (50,150):
                for impulse in (.75,1.5,2.25,3.0):
                    events={1900:q.FWD,3500:q.IDLE}
                    name=f'hand_{drag}_{ticks}_{impulse}'
                    yield (name,'push',events,16,drag,0,0,(5500,ticks,0,impulse)),.08,0
    if 'rear' in groups:
        for drag in (0,1):
            for moved in (0,1):
                for height in (0,.08):
                    for impulse in (2.,3.,4.,5.):
                        events={1900:q.FWD,3500:q.IDLE} if moved else {}
                        name=f'rear_{drag}_{moved}_{int(height*1000)}_{impulse}'
                        yield (name,'push',events,16,drag,0,0,(5500,75,0,impulse)),height,0
    if 'stop' in groups or 'hold' in groups:
        for drag in (0,1):
            for direction in (-1,1):
                for bias in (0,.02,-.02):
                    for load in (0,-1.0,1.0):
                        long='hold' in groups
                        if long and (direction<0 or (bias,load) not in [(0,0),(-.02,-1.),(.02,1.),(0,-1.),(-.02,0)]): continue
                        name=f'stop_{drag}_{direction}_{bias}_{load}'
                        events={2000:q.FWD if direction>0 else q.BACK,4400:q.IDLE}
                        yield (name,'park',events,82 if long else 23,drag,0,0,None,(0.,0.,bias)),0,load

def check(task):
    dll,version,case,out,height,load,keep=task
    info={}
    # Add the moment of a push applied above the COM. A separate constant
    # fore/aft load emulates a force on the chassis, not an encoder offset.
    step=q.MJ.mj_step
    save=np.savetxt
    def loaded_step(m,d):
        force=d.xfrc_applied[1]
        force[4]=height*force[0]
        original=force[0]
        if d.time>3.5: force[0]+=load
        step(m,d)
        force[0]=original
    def metrics(path,a,*args,**kw):
        t=a[:,0]
        disp=a[:,10]
        window=t>=t[-1]-5
        info.update(last5_mm=round(1000*(disp[-1]-disp[window][0]),3),
            last5_span_mm=round(np.ptp(disp[window])*1000,3),anchor_end=int(a[-1,71]),
            motion_end=int(a[-1,24]),end_cmd=round(a[-1,4],5),
            end_target=round(a[-1,3],5),end_pos_err_mm=round((a[-1,14]-a[-1,13])*1000,2),
            wheel_peak=round(abs(a[:,[31,34]]).max(),4),max_back_stop_mm='',
            after_push_peak_m='',end_push_m='')
        if case[0].startswith('stop') and t[-1]>9:
            d=(disp[t>=8.8]-disp[t>=8.8][0])*(1 if case[2][2000]==q.FWD else -1)
            info['max_back_stop_mm']=round(np.max(np.maximum.accumulate(d)-d)*1000,2)
        if case[7] and len(t)>case[7][0]:
            d=disp[case[7][0]:]-disp[case[7][0]]
            info.update(after_push_peak_m=round(abs(d).max(),4),end_push_m=round(d[-1],4))
        info.update(last30_mm='',last30_speed_mm_s='',last30_span_mm='',ref_last30_mm='')
        if len(a)>15000:
            i=-15001
            dx=(disp[i:]-disp[i])*math.cos(a[i,12])+(a[i:,11]-a[i,11])*math.sin(a[i,12])
            info.update(last30_mm=round(dx[-1]*1000,3),last30_speed_mm_s=round(dx[-1]*1000/30,4),
                        last30_span_mm=round(np.ptp(dx)*1000,3),ref_last30_mm=round((a[-1,13]-a[i,13])*1000,3))
        info.update(park_status='',park_30_mm='',park_stop_s='')
        if case[1]=='park':
            from summarize_r22 import first_window, drift_status
            name=case[0]
            release=8.8 if name.startswith('stop_') else (10.9 if '_after_push_' in name else 4.8 if '_never_' in name else 10.8)
            mask=(t>=release)&(abs(a[:,4])<1e-6)&(abs(a[:,6])<1e-6)&(abs(a[:,9])<.02)&(abs(a[:,8])<.08)
            k=first_window(mask)
            if k is None:
                info['park_status']='no_stop_window'
            else:
                info['park_stop_s']=t[k]
                info['park_status']='insufficient_60s'
                if len(t)-k>=30001:
                    tail=a[k+15000:k+30001]
                    status,ds=drift_status(tail[:,10]*math.cos(a[k,12])+tail[:,11]*math.sin(a[k,12]))
                    info.update(park_status=status,park_30_mm=round(1000*sum(ds),3))
        if keep: save(path,a,*args,**kw)
    try:
        np.savetxt=metrics
        if height or load: q.MJ.mj_step=loaded_step
        row=q.trial((dll,version,case,out,False))
    finally:
        q.MJ.mj_step=step
        np.savetxt=save
    if not keep: row['trace']=''
    return dict(**row,**info)

def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--sources',nargs='+',required=True, type=Path)
    ap.add_argument('--groups',default='push,rear')
    ap.add_argument('--out',required=True,type=Path)
    ap.add_argument('--workers',type=int,default=10)
    ap.add_argument('--keep',action='store_true')
    args=ap.parse_args()
    args.out.mkdir(parents=True,exist_ok=False)
    todo=[]
    for source in args.sources:
        q.HOST.FULL_USER=source.resolve()
        dll=q.instrumented_build(args.out/source.name)
        for c,h,l in scenarios(set(args.groups.split(','))):
            todo.append((dll,source.name,c,args.out.resolve(),h,l,args.keep))
    assert todo and len(set((t[1],t[2][0]) for t in todo))==len(todo)
    with ProcessPoolExecutor(args.workers) as pool, (args.out/'summary.csv').open('w',newline='',encoding='utf-8') as fp:
        for i,row in enumerate(pool.map(check,todo)):
            if not i:
                w=csv.DictWriter(fp,fieldnames=row)
                w.writeheader()
            w.writerow(row)
            fp.flush()
    print('Completed',len(todo))

if __name__=='__main__':
    main()

