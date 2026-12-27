"""R34 CH3 height, speed and stationary righting tests on the host build."""
import argparse, csv
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import verify_full_r26 as rise
import verify_full_r29 as jump
host=rise.host

def jobs(dll,mode):
    if mode=='range':
        for speed,levels in ((0,(105,110,120,130,140,150,160,170,180,190,200)),
                             (.45,(120,130,150,170,185)),(-.45,(120,130,150,170,185)),
                             (.90,(130,150,170)),(-.90,(130,150,170)),
                             (1.,(130,150,170)),(-1.,(130,150,170))):
            for mm in levels:
                for drag in (0,1):
                    for lag,tau in ((4,6),(6,8)):
                        yield dll,dict(speed=speed,height=mm,drag=drag,lag=lag,tau=tau)
    if mode=='combined':
        for speed,levels in ((0.,(105,125,175,200)),(1.,(120,150,185)),(-1.,(120,150,185))):
            for mm in levels:
                for drag in (0,1):
                    for offset in (-.006,-.003,.003,.006):
                        for lag,tau in ((4,6),(6,8)):
                            yield dll,dict(speed=speed,height=mm,drag=drag,com=offset,lag=lag,tau=tau)
    if mode=='load':
        for speed in (0.,.45,-.45):
            for drag in (0,1):
                for offset in (-.010,-.008,-.006,-.004,.004,.006,.008,.010):
                    for lag,tau in ((4,6),(6,8)):
                        yield dll,dict(speed=speed,drag=drag,com=offset,lag=lag,tau=tau)
    if mode=='settle':
        for speed in (0.,.45,-.45):
            for drag in (0,1):
                for p in ('ripple34','shock34','sticks34','gyro34','skew34','feedback34'):
                    for at in (230,380):
                        yield dll,dict(speed=speed,drag=drag,perturb=p,at=at)
    if mode=='bank':
        for side in (1,-1):
            for length,sweep,other,b in ((.158,-.36,.158,-.36),(.158,-.36,.106,0.),
                                         (.106,0.,.158,-.36),(.135,0.,.135,0.),(.20,0.,.106,0.)):
                for bank in (-4.,-3.3,3.3,4.):
                    for profile in ('floor','stiff'):
                        yield (dll,side,length,1,.6,0.,0.,0,profile,sweep,other,b,dict(noise='bank'+str(bank)))
    if mode=='rest':
        for side in (1,-1):
            for length in (.106,.135,.165,.20):
                for noise in ('hip','wheel','gyro','gravity','positive','negative'):
                    for profile in ('floor','stiff'):
                        yield (dll,side,length,1,.6,0.,0.,0,profile,0.,length,0.,dict(noise=noise))

if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('--src',type=Path,required=True)
    ap.add_argument('--out',type=Path,required=True)
    ap.add_argument('--workers',type=int,default=8)
    ap.add_argument('--mode',choices=['range','settle','rest','load','bank','combined'],required=True)
    args=ap.parse_args()
    path=args.out.resolve()
    path.mkdir(parents=True,exist_ok=False)
    host.FULL_USER=args.src.resolve()
    dll=host.build_full(path)
    run=rise.run if args.mode in ('rest','bank') else jump.trial
    cases=list(jobs(dll,args.mode))
    with ProcessPoolExecutor(args.workers) as pool,(path/'summary.csv').open('w',newline='') as f:
        passed=0
        for i,row in enumerate(pool.map(run,cases)):
            if args.mode in ('rest','bank'):row.update(noise=cases[i][-1]['noise'],right=cases[i][-3],sweepR=cases[i][-2])
            if not i:
                w=csv.DictWriter(f,fieldnames=list(row))
                w.writeheader()
            w.writerow(row)
            f.flush()
            passed+=row['ok']
    print('Passed',passed,'of',len(cases))
