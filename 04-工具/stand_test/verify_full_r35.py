"""R35 straight rolling jumps. Full CH2/CH3/CH5 input and MuJoCo contact model."""
import argparse
import csv
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from verify_full_r29 import host, trial


def jobs(dll,mode):
    for sign in (1,-1):
        for drag in (0,1):
            if mode=='speed':
                for v in (.5,1.,1.1,1.25,1.5,1.75,2.,2.1):
                    for lag,tau in ((4,6),(6,8)):
                        yield dll,dict(speed=sign*v,drag=drag,lag=lag,tau=tau,measure=True)
            if mode=='conditions':
                for v in (1.2,1.6,2.):
                    for opts in (dict(mu=.45),dict(mu=.9),dict(available=8.),
                                 dict(available=5.2),dict(lag=2,tau=4),dict(lag=6,tau=8,curve='strong'),
                                 dict(skew=.05),dict(skew=-.05),dict(perturb='trim35'),
                                 dict(com=.003,skew=.05,lag=6,tau=8),dict(com=-.003,skew=.05,lag=6,tau=8)):
                        yield dll,dict(speed=sign*v,drag=drag,measure=True,**opts)
            if mode=='height':
                for v in (1.2,1.6,2.):
                    for height in (130,140,165,175):
                        yield dll,dict(speed=sign*v,drag=drag,height=height,measure=True,runup=abs(v)*4+1.)
            if mode=='release':
                for v in (1.2,1.6,2.):
                    for ms in (440,540,640,760,920):
                        yield dll,dict(speed=sign*v,drag=drag,release=ms,measure=True)
            if mode=='guards':
                for perturb in ('brake35','reverse35','cancel35','turn35'):
                    yield dll,dict(speed=sign*1.6,drag=drag,perturb=perturb,measure=True)
                for v in (2.2,2.5,3.):
                    yield dll,dict(speed=sign*v,drag=drag,perturb='high35',measure=True)
            if mode=='delay':
                for v in (1.2,1.6,2.):
                    for cap in (5.2,8.,18.):
                        for slow in (0,12,20):
                            yield dll,dict(speed=sign*v,drag=drag,available=cap,lag=8,tau=9,slow=slow,measure=True)
            if mode=='early':
                for v in (1.2,1.6,2.):
                    for runup in (.6,1.5,2.5,3.5,4.5):
                        yield dll,dict(speed=sign*v,drag=drag,runup=runup,measure=True)


if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('--src',type=Path,required=True)
    ap.add_argument('--out',type=Path,required=True)
    ap.add_argument('--mode',choices=('speed','conditions','height','release','early','guards','delay'),required=True)
    ap.add_argument('--workers',type=int,default=8)
    args=ap.parse_args()
    path=args.out.resolve()
    path.mkdir(parents=True,exist_ok=False)
    host.FULL_USER=args.src.resolve()
    cases=list(jobs(host.build_full(path),args.mode))
    with ProcessPoolExecutor(args.workers) as pool,(path/'summary.csv').open('w',newline='') as f:
        passed=held=0
        for i,row in enumerate(pool.map(trial,cases)):
            if args.mode=='early':row['runup']=cases[i][1]['runup']
            if args.mode=='guards':
                row['blocked_ok']=int(row['count']==0 and row['reason']=='STAND' and
                                      row['stop']==0 and row['tol']==0 and row['ms']>=2598)
            if not i:
                writer=csv.DictWriter(f,fieldnames=row.keys())
                writer.writeheader()
            writer.writerow(row)
            f.flush()
            passed+=row.get('blocked_ok',row['ok'])
            held+=row['carry_ok'] if args.mode=='early' else row['run_ok']
    print(args.mode,passed,'completed,',held,'held speed of',len(cases))
