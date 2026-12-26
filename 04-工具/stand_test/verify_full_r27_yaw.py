"""Stationary yaw in both directions and a reversal under asymmetric drag."""
import argparse,csv,tempfile
from pathlib import Path
import numpy as np
from concurrent.futures import ProcessPoolExecutor
import verify_full_terrain as sim
host=sim.host

def trial(task):
    dll,stick,drag,reverse,substeps=task
    events={600:(992,992,stick),8100:sim.idle}
    if reverse:events[4350]=(992,992,1983-stick)
    with tempfile.TemporaryDirectory(dir=dll.parent.parent) as td:
        ctx=host.Context(Path(td),dll,None,None,None,None)
        gap=0.
        def observe(row,d,tires,*args):
            nonlocal gap
            if row[15]:
                for i in tires:
                    vertical=abs(d.geom_xmat[i,8])
                    gap=max(gap,d.geom_xpos[i,2]-.068*np.sqrt(max(0.,1.-vertical**2))-.0135*vertical)
        try:
            lib=ctx.fresh_full()
            r=sim.simulate(lib,'spin',events,23,substeps=substeps,observe=observe,drag=drag,filtered=True,measure=True)
        finally:ctx.unload()
    window=r[1950:2300]
    a=window[:,14].mean()
    b=r[7750:8100,14].mean()
    return dict(version=dll.parent.parent.name,substeps=substeps,stick=stick,drag=drag,reverse=reverse,
        cmd=round(window[:,13].mean(),3),yaw=round(a,3),second=round(b,3),
        peak=round(abs(r[:,14]).max(),3),margin=round(r[:,5].min(),2),
        tilt=round(abs(r[:,3:5]).max(),2),gap_mm=round(gap*1000,4),unload=round(r[:,15].sum(),2),
        final=round(abs(r[-250:,14]).max(),3),park=int(not r[-1,9]))
if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('--src',type=Path,nargs='+',required=True)
    ap.add_argument('--out',type=Path,required=True)
    ap.add_argument('--substeps',type=int,nargs='+',default=[4,12])
    args=ap.parse_args()
    folder=args.out.resolve();folder.mkdir(parents=True,exist_ok=False)
    cases=[]
    for src in args.src:
        host.FULL_USER=src.resolve()
        dll=host.build_full(folder/src.name)
        cases.extend((dll,s,d,rev,sub) for sub in args.substeps for s in (172,1811) for d in (0,1) for rev in (0,1))
    with ProcessPoolExecutor(8) as pool,(folder/'summary.csv').open('w',newline='') as f:
        for i,row in enumerate(pool.map(trial,cases)):
            if not i:
                w=csv.DictWriter(f,fieldnames=list(row));w.writeheader()
            w.writerow(row);f.flush(); print(row)

