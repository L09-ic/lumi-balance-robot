"""R27 staircase sweep. Per-case disturbance starts after the same run-up."""
from pathlib import Path
import csv, tempfile, argparse
from concurrent.futures import ProcessPoolExecutor
import numpy as np
import verify_full_terrain as sim
host=sim.host

def trial(task):
    dll,h,tread,count,speed,drag,trace,cap=task
    edge=speed*3.65
    events={600:(1052+round(253*speed),992,992)}
    # Capture the approach, all stair flights and recovery on the lower floor.
    with tempfile.TemporaryDirectory(dir=host.ROOT/'99-临时文件') as tmp:
        ctx=host.Context(Path(tmp),dll,None,None,None,None)
        try:
            lib=ctx.fresh_full()
            r,tol,stops=sim.simulate(lib,'steps',events,12,step_mm=h,drag=drag,
                filtered=True,measure=True,kind='down',wall_x=edge,drop_angle=0,
                stairs=(count,tread*.001),transient_cap=cap)
            reason=lib.status_text().decode()
        finally:ctx.unload()
    ix=np.flatnonzero(r[:,29]>=edge)
    start=max(0,int(ix[0])-4) if len(ix) else 0
    p=r[start:]
    if trace:
        np.savetxt(trace,r,delimiter=',',fmt='%.5f')
    landed=int(np.bitwise_or.reduce(p[:,28].astype(int)))==3
    complete=bool(len(r)==6000 and landed and r[-1,12]>edge+(count-1)*tread*.001+.4
             and np.max(abs(r[-250:,3:5]))<5 and r[-1,23]>.3 and not r[-1,33])
    good=complete and not tol and not stops and p[:,5].min()>0 and abs(p[:,3:5]).max()<12
    return dict(version=dll.parent.parent.name,plant_cap=cap,h=h,tread=tread,n=count,speed=speed,drag=drag,
        ok=int(good),complete=int(complete),entry=round(p[0,23],2),end=r[-1,0],dist=round(p[-1,29]-edge,3),
        margin=round(p[:,5].min(),2),pitch=round(abs(p[:,3]).max(),2),roll=round(abs(p[:,4]).max(),2),
        drops=int(r[-1,30]),diag=int(r[-1,32]),hits=int(r[-1,24]),stops=stops,tol=tol,body=int(r[-1,33]),
        reason=reason,peak=round(p[:,31].max(),2),gyro=int(p[-1,26]-p[0,26]))

def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--src',type=Path,nargs='+',required=True)
    ap.add_argument('--out',type=Path,required=True)
    ap.add_argument('--workers',type=int,default=9)
    ap.add_argument('--small',action='store_true')
    ap.add_argument('--trace',action='store_true')
    ap.add_argument('--cap',type=float,default=9.)
    args=ap.parse_args()
    folder=args.out.resolve();folder.mkdir(parents=True,exist_ok=False)
    cases=[]
    for src in args.src:
        host.FULL_USER=src.resolve()
        dll=host.build_full(folder/src.name)
        for h,tread,count in ([(150,300,6)] if args.small else [(80,300,6),(120,300,6),(150,300,6),(150,260,8),(170,300,6),(150,350,6)]):
            for speed in (1.5,2.,2.5,3.):
                for drag in (0,1):
                    trace=folder/(src.name+'_'+str(len(cases))+'.csv') if args.trace else None
                    cases.append((dll,h,tread,count,speed,drag,trace,args.cap))
    with ProcessPoolExecutor(args.workers) as pool,(folder/'summary.csv').open('w',newline='') as f:
        for i,row in enumerate(pool.map(trial,cases)):
            if not i:
                w=csv.DictWriter(f,fieldnames=list(row));w.writeheader()
            w.writerow(row);f.flush()
    print('Completed',len(cases))
if __name__=='__main__':main()

