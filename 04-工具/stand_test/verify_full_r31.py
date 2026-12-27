"""Front righting handoff and airborne pitch stress comparisons, offline only."""
from pathlib import Path
import csv,argparse,random
from concurrent.futures import ProcessPoolExecutor
import verify_full_r26 as rise
import verify_full_r29 as jump
host=rise.host

def jobs(dll,mode):
    if mode=='front':
        for profile in ('floor','stiff','wheel','base','load','hip'):
            for mu in (.4,.6,.8):
                for com in (-.012,-.008,-.004,0.,.004,.008,.012,.016):
                    yield (dll,1,.106,1,mu,com,1.2,0,profile)
    elif mode=='mixed':
        # Fixed, independent draw of combined conditions with nose-down disturbance.
        rng=random.Random(3107)
        for i in range(96):
            yield (dll,dict(speed=rng.choice([0.,.3,-.3,.65,-.65]),drag=i%2,
                mu=rng.uniform(.48,.86),lag=rng.choice([2,4,6]),tau=rng.uniform(4.,8.),
                com=rng.uniform(-.003,.003),skew=rng.uniform(-.04,.04),
                fore=rng.uniform(-.10,.10),impulse=rng.uniform(.025,.085),
                impulse_ms=rng.randrange(66,156,2)))
    elif mode=='jump':
        for speed in (0.,.5,-.5):
            for drag in (0,1):
                for arm in (-1,1):
                    for impulse in (.015,.025,.035,.045,.070,.095,.120):
                        for delay in (65,130):
                            yield (dll,dict(speed=speed,drag=drag,impulse=arm*impulse,impulse_ms=delay))
                    for fore in (.10,.15):
                        for lag,tau in [(4,6),(6,8)]:
                            yield (dll,dict(speed=speed,drag=drag,lag=lag,tau=tau,fore=fore*arm,com=arm*.003))

if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('--src',type=Path,required=True)
    ap.add_argument('--out',type=Path,required=True)
    ap.add_argument('--workers',type=int,default=8)
    ap.add_argument('--mode',choices=['front','jump','mixed'],required=True)
    args=ap.parse_args()
    path=args.out.resolve();path.mkdir(parents=True,exist_ok=False)
    host.FULL_USER=args.src.resolve()
    dll=host.build_full(path)
    run=rise.run if args.mode=='front' else jump.trial
    cases=list(jobs(dll,args.mode))
    with ProcessPoolExecutor(args.workers) as pool,(path/'summary.csv').open('w',newline='') as f:
        passed=0
        for i,row in enumerate(pool.map(run,cases)):
            if not i:w=csv.DictWriter(f,fieldnames=list(row));w.writeheader()
            w.writerow(row);f.flush()
            passed+=row['ok']
    print('Passed',passed,'of',len(cases))
