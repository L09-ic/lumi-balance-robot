"""CH6 front and rear starts near full extension, original R26 scoring.
qerr is a simulated error in the absolute hip angles in degrees.
The physical plant is always initialized within the mechanical travel.
"""
import argparse, csv
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import verify_full_r26 as rise
host=rise.host


def jobs(dll,mode):
    for side in (1,-1):
        for profile in ('floor','stiff'):
            if mode=='nominal':
                for l in (.2,.21,.212,.21395):
                    for other in (l,.106):
                        for noise in ('still','bank5','bank-5','slope1.5','slope-1.5'):
                            yield (dll,side,l,1,.6,0.,0.,0,profile,0.,other,0.,dict(noise=noise))
            if mode=='end':
                for left,right in ((.21395,.21395),(.21395,.15),(.106,.21395),(.21395,.106)):
                    for delta in (-1.,-2.,-2.75,-3.5):
                        for how in ('relax','fixed'):
                            bias=tuple(delta if l==.21395 else 0. for l in (left,left,right,right))
                            yield (dll,side,left,1,.6,0.,0.,0,profile,0.,right,0.,
                                   dict(noise=how,qerr=bias))
            if mode=='offset':
                for delta in (-2.,-3.5):
                    for mask in (1,2,4,8,5,10,6,9):
                        for how in ('fixed','relax'):
                            bias=tuple(delta if (mask>>i)&1 else 0. for i in range(4))
                            yield (dll,side,.21395,1,.6,0.,0.,0,profile,0.,.21395,0.,
                                   dict(noise=how,qerr=bias))
            if mode=='jitter':
                for l in (.2,.212,.21395):
                    for other in (l,.106):
                        for noise in ('briefHip','briefRate','bothHip','briefZ'):
                            yield (dll,side,l,1,.6,0.,0.,0,profile,0.,other,0.,dict(noise=noise))
                for other in (.106,.15,.21395):
                    for noise in ('edgeQ','edgeEach'):
                        yield (dll,side,.21395,1,.6,0.,0.,0,profile,0.,other,0.,
                               dict(noise=noise,qerr=(-1.78,-1.78,0.,0.)))
            if mode=='mixed':
                for left,right in ((.21395,.21395),(.21395,.106),(.15,.21395)):
                    for noise in ('bank4','bank-4','slope1.5','slope-1.5','briefHip','briefRate'):
                        bias=tuple(-2.5 if l==.21395 else 0. for l in (left,left,right,right))
                        yield (dll,side,left,1,.6,0.,0.,0,profile,0.,right,0.,dict(noise=noise,qerr=bias))


if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('--src',type=Path,required=True)
    ap.add_argument('--out',type=Path,required=True)
    ap.add_argument('--mode',choices=('nominal','end','offset','mixed','jitter'),required=True)
    ap.add_argument('--workers',type=int,default=8)
    args=ap.parse_args()
    path=args.out.resolve()
    path.mkdir(parents=True,exist_ok=False)
    host.FULL_USER=args.src.resolve()
    cases=list(jobs(host.build_full(path),args.mode))
    with ProcessPoolExecutor(args.workers) as pool,(path/'summary.csv').open('w',newline='') as f:
        passed=blue=0
        for i,row in enumerate(pool.map(rise.run,cases)):
            cfg=cases[i][-1]
            row.update(noise=cfg['noise'],right=cases[i][-3],qerr=cfg.get('qerr',''))
            if not i:
                writer=csv.DictWriter(f,fieldnames=row.keys())
                writer.writeheader()
            writer.writerow(row)
            f.flush()
            passed+=row['ok']
            blue+=row['blue']
    print(args.mode,'blue',blue,'passed',passed,'of',len(cases))
