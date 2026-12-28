"""R39: fallen with wheel swept away from the grounded idlers.
The two knees of a single leg are near opposite stops. The mechanical
angles use the CAD interval except in the explicit stop sensitivity study.
"""
import argparse, csv
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import numpy as np
import verify_full_r26 as rise
host=rise.host


def leg(outer,inner):
    a,b=np.radians((outer,inner))
    A=-.09*np.sin(a);B=.09*np.cos(a);C=.09*np.sin(b);D=.09*np.cos(b);dx=.095+C-A;dz=D-B
    h=np.sqrt(.16**2/(dx**2+dz**2)-.25)
    x=(A+C)/2-h*dz;z=(B+D)/2+h*dx
    return float(np.hypot(x,z)),float(np.arctan2(-x,z))


pair=(84.13,26.75)

def matrix(mode):
    if mode=='photo':
        for a,b in [(0,0),(1,-1),(2,0),(0,-2),(2,-2),(3,-3),(4,-4),(0,-4),(4,0)]:
            for bias in ((a,b,a,b),(a,b,0,0),(0,0,a,b)) if a or b else ((0,0,0,0),):
                yield pair,pair,bias,'static'
    if mode=='stops':
        # Hard-stop locations varied physically, no encoder bias here.
        for high in (84.13826,86.3,87.5,88.1):
            for low in (26.743018,24.5,23.,22.8):
                for noise in ('still','bank3','bank-3'):
                    yield (high,low),(high,low),(0,0,0,0),noise
    if mode=='near':
        for other in [(80,27),(75,28),(84,35),(70,35),(78,46),(84,84),(60,60)]:
            for left,right in ((pair,other),(other,pair)):
                for a,b in ((0,0),(2.5,-2.5)):
                    bias=(a,b,0,0) if left==pair else (0,0,a,b)
                    yield left,right,bias,'static'
    if mode=='noise':
        for bias in ((0,0,0,0),(2.5,-2.5,2.5,-2.5),(0,-3,3,0)):
            for noise in ('bank4','bank-4','slope1.5','slope-1.5','briefRate','briefHip','briefZ','bothHip'):
                yield pair,pair,bias,noise


def jobs(dll,mode):
    for side in (1,-1):
        for profile in ('floor','stiff'):
            for left,right,bias,noise in matrix(mode):
                l,a=leg(*left)
                r,b=leg(*right)
                if side<0:bias=(bias[1],bias[0],bias[3],bias[2])
                cfg=dict(noise=noise,qerr=bias,left=left,right=right,mode=mode)
                yield dll,side,l,1,.6,0.,0.,0,profile,a,r,b,cfg


def trial(job):
    cfg=job[-1]
    if cfg['mode']!='stops':
        return rise.run(job)
    # Workers are separate processes. Restore the nominal plant even on failure.
    old=rise.plant.STOP_DEG
    high,low=cfg['left']
    try:
        rise.plant.STOP_DEG=(90.-high,90.-low)
        return rise.run(job)
    finally:
        rise.plant.STOP_DEG=old


if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('--src',type=Path,required=True)
    ap.add_argument('--out',type=Path,required=True)
    ap.add_argument('--mode',choices=('photo','near','noise','stops'),required=True)
    ap.add_argument('--workers',type=int,default=8)
    args=ap.parse_args()
    path=args.out.resolve()
    path.mkdir(parents=True,exist_ok=False)
    host.FULL_USER=args.src.resolve()
    cases=list(jobs(host.build_full(path),args.mode))
    with ProcessPoolExecutor(args.workers) as pool,(path/'summary.csv').open('w',newline='') as f:
        passed=blue=0
        for i,row in enumerate(pool.map(trial,cases)):
            cfg=cases[i][-1]
            row.update(noise=cfg['noise'],left_q=cfg['left'],right_q=cfg['right'],qerr=cfg.get('qerr',''))
            if not i:
                writer=csv.DictWriter(f,fieldnames=row.keys())
                writer.writeheader()
            writer.writerow(row)
            f.flush()
            passed+=row['ok']
            blue+=row['blue']
    print(args.mode,'blue',blue,'passed',passed,'of',len(cases))
