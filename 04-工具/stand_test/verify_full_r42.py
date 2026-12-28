"""R42 two-tire ground clearance, rolling launch and cancellation checks."""
import argparse,csv
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor
from verify_full_r29 import host,trial

def jobs(dll,mode):
    for drag in (0,1):
        if mode=='vertical':
            for lag,tau in ((2,4),(4,6),(6,8),(8,9)):
                for opts in ({},dict(available=8.),dict(available=5.2),dict(skew=.05),dict(com=.003),dict(com=-.003),dict(curve='strong')):
                    yield dll,dict(speed=0.,drag=drag,measure=True,lag=lag,tau=tau,**opts)
        if mode=='response':
            for lag,tau in ((2,5),(4,4),(4,7),(6,6),(6,9),(8,8),(8,9)):
                for curve in ('rated','strong'):
                    for skew,com in ((0.,0.),(.04,0.),(0.,.004),(0.,-.004)):
                        yield dll,dict(speed=0.,lag=lag,tau=tau,curve=curve,drag=drag,skew=skew,com=com,measure=True)
        for sign in (1,-1):
            if mode=='brake':
                for v in (1.4,2.,2.4,2.6):
                    for ms in (440,570,700,920):
                        yield dll,dict(speed=sign*v,drag=drag,measure=True,release=ms)
            if mode=='cruise':
                for v in (.8,1.2,1.6,2.,2.2,2.4,2.6,2.8,3.):
                    for lag,tau in ((4,6),(6,8)):
                        yield dll,dict(speed=sign*v,drag=drag,measure=True,lag=lag,tau=tau)
            if mode=='rough':
                for v in (.8,1.4,1.9,2.4):
                    for noise in ('ripple36','gyro36','hip36','wheel36','rc42','stick36','feedback34','mix42','vibe'):
                        yield dll,dict(speed=sign*v,drag=drag,measure=True,perturb=noise,at=70)
            if mode=='squat':
                for v in (.75,1.25,1.7,2.):
                    for noise in ('chassis42','buzz42','burst42','trim42','body42','pitch42','motor42'):
                        yield dll,dict(speed=sign*v,drag=drag,measure=True,perturb=noise,at=90)
            if mode=='load':
                for v in (1.2,1.8,2.4):
                    for com in (-.008,-.005,.005,.008):
                        for lag,tau in ((4,6),(6,8),(8,9)):
                            yield dll,dict(speed=sign*v,drag=drag,com=com,measure=True,lag=lag,tau=tau)
            if mode=='cancel':
                for v in (1.5,2.4):
                    for noise in ('brake35','reverse35','cancel35','turn35','later42','shake42','skew42','yaw42'):
                        yield dll,dict(speed=sign*v,drag=drag,measure=True,perturb=noise,at=70)
                for v in (2.8,3.):
                    yield dll,dict(speed=sign*v,drag=drag,measure=True)

if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('--src',type=Path,required=True)
    ap.add_argument('--out',type=Path,required=True)
    ap.add_argument('--mode',choices=('vertical','cruise','rough','load','cancel','squat','response','brake'),required=True)
    ap.add_argument('--workers',type=int,default=10)
    args=ap.parse_args()
    path=args.out.resolve()
    path.mkdir(parents=True,exist_ok=False)
    host.FULL_USER=args.src.resolve()
    cases=list(jobs(host.build_full(path),args.mode))
    with ProcessPoolExecutor(args.workers) as pool,(path/'summary.csv').open('w',newline='') as f:
        passed=held=0
        for i,row in enumerate(pool.map(trial,cases)):
            if args.mode=='cancel':
                row['blocked_ok']=int(row['count']==0 and row['reason']=='STAND' and
                                      row['stop']==0 and row['tol']==0 and row['ms']>=2598)
            if not i:
                w=csv.DictWriter(f,fieldnames=row.keys())
                w.writeheader()
            w.writerow(row)
            f.flush()
            passed+=row.get('blocked_ok',row['ok'])
            held+=row['run_ok']
    print(args.mode,passed,'completed,',held,'held speed of',len(cases))
