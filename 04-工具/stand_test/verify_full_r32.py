"""R32 offline comparisons. Keep R26/R29 pass criteria and actual host C control loop."""
import argparse, csv
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor
import verify_full_r26 as rise
import verify_full_r29 as jump

host = rise.host
# Vary wheel torque gain / inertia / response independently of launch logic.
rise.profiles.update({
    'quick': (.08, .10, .015, 1.08, .004, .95),
    'light': (.06, .10, .015, 1.12, .006, .85),
    'coast': (.025, .04, .010, 1.00, .008, 1.1),
    'delay': (.04, .10, .015, 1.10, .011, 1.25),
})


def jobs(dll,mode):
    if mode=='front':
        for profile in ('floor','quick','light','coast','delay','lag'):
            for drag in (0,1):
                for mu in (.50,.80):
                    for com in (-.006,0.,.006,.010,.014,.018):
                        yield (dll,1,.106,drag,mu,com,1.2,0,profile)
    elif mode=='surge':
        for profile in ('floor','quick','delay'):
            for drag in (0,1):
                for com in (0.,.006,.012,.016):
                    for surge in (.20,.40,.60,.80):
                        yield (dll,1,.106,drag,.75,com,1.2,0,profile,dict(surge=surge))
    elif mode=='launch':
        for speed in (0.,.45,-.45):
            for drag in (0,1):
                for slow in (16,20,22,24):
                    for available in (5.2,8.,18.):
                        yield (dll,dict(speed=speed,drag=drag,slow=slow,available=available))
                for skew in (0.,.05):
                    for lag,tau in [(2,3),(4,5),(6,8),(8,9)]:
                        for curve in ('rated','strong'):
                            yield (dll,dict(speed=speed,drag=drag,lag=lag,tau=tau,curve=curve,skew=skew))
    elif mode=='squat':
        for speed in (0.,.45,-.45):
            for drag in (0,1):
                for perturb in ('vibe','ripple','bump','sample','offset','hip','wheel','settle'):
                    for at in (210,390):
                        yield (dll,dict(speed=speed,drag=drag,perturb=perturb,at=at))


if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('--src',type=Path,required=True)
    ap.add_argument('--out',type=Path,required=True)
    ap.add_argument('--workers',type=int,default=8)
    ap.add_argument('--mode',choices=['front','launch','squat','surge'],required=True)
    args=ap.parse_args()
    path=args.out.resolve()
    path.mkdir(parents=True,exist_ok=False)
    host.FULL_USER=args.src.resolve()
    dll=host.build_full(path)
    run=rise.run if args.mode in ('front','surge') else jump.trial
    cases=list(jobs(dll,args.mode))
    with ProcessPoolExecutor(args.workers) as pool,(path/'summary.csv').open('w',newline='') as f:
        passed=0
        for i,row in enumerate(pool.map(run,cases)):
            if not i:
                w=csv.DictWriter(f,fieldnames=list(row))
                w.writeheader()
            w.writerow(row)
            f.flush()
            passed+=row['ok']
    print('Passed',passed,'of',len(cases))
