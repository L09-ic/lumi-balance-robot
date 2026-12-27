"""R33 A/B, offline only. Keep the R26/R29 scoring and production controller."""
import argparse, csv, math
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import verify_full_r26 as rise
import verify_full_r29 as jump
host=rise.host


def jobs(dll,mode):
    if mode=='drive':
        for speed in (0.,.45,-.45):
            for drag in (0,1):
                for lag,tau in ((4,6),(6,8),(8,9)):
                    for delay in (8,12,16,20):
                        for cap in (5.2,8.,12.,18.):
                            yield (dll,dict(speed=speed,drag=drag,slow=delay,lag=lag,tau=tau,available=cap))
    elif mode=='prep':
        for speed in (0.,.45,-.45):
            for drag in (0,1):
                for at in (112,260,350,404):
                    for p in ('rateP','rateR','bounce','rpm'):
                        yield (dll,dict(speed=speed,drag=drag,perturb=p,at=at))
    elif mode=='sensor':
        for speed in (0.,.45,-.45):
            for drag in (0,1):
                for delay in (12,16,18,20):
                    for cap in (5.2,8.,12.,18.):
                        yield (dll,dict(speed=speed,drag=drag,slow=delay,available=cap,perturb='hip_rate',at=24))
    elif mode in ('edge','roll'):
        for side in (1,-1):
            if mode=='edge':
                for leg in ((.157,-.36),(.158,-.36),(.159,-.35),(.162,-.34),(.165,-.316),(.168,-.30),(.175,-.24),(.19,-.16)):
                    for other in (leg,(.106,0.),(.145,.28),(.16,.32),(.155,.31)):
                        for left,right in dict.fromkeys([(leg,other),(other,leg)]):
                            yield (dll,side,left[0],1,.60,0.,0.,0,'floor',left[1],right[0],right[1])
            else:
                for length in (.106,.135,.165,.200):
                    for offset in (-24,-14,-10,10,14,24):
                        yield (dll,side,length,1,.60,0.,0.,0,'floor',0.,length,0.,dict(roll_error=offset))
    elif mode=='rests':
        for side in (1,-1):
            for length in (.130,.145,.160,.175,.190):
                for angle in (-.44,-.40,-.36,-.32,-.28,-.24,-.20,-.16):
                    if not all(26.75<abs(math.degrees(q-math.pi/2))<84.13 for q in rise.plant.inverse(length,angle*side)[::2]):
                        continue
                    for left,right in [((length,angle),(length,angle)),((.106,0.),(length,angle)),((length,angle),(.106,0.))]:
                        yield (dll,side,left[0],1,.60,0.,0.,0,'floor',left[1],right[0],right[1])


if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('--src',type=Path,required=True)
    ap.add_argument('--out',type=Path,required=True)
    ap.add_argument('--workers',type=int,default=8)
    ap.add_argument('--mode',choices=['drive','rests','edge','roll','prep','sensor'],required=True)
    args=ap.parse_args()
    path=args.out.resolve()
    path.mkdir(parents=True,exist_ok=False)
    host.FULL_USER=args.src.resolve()
    dll=host.build_full(path)
    run=rise.run if args.mode in ('edge','roll','rests') else jump.trial
    cases=list(jobs(dll,args.mode))
    with ProcessPoolExecutor(args.workers) as pool,(path/'summary.csv').open('w',newline='') as f:
        passed=0
        for i,row in enumerate(pool.map(run,cases)):
            if args.mode in ('edge','roll','rests'):
                row.update(right=cases[i][10],right_angle=round(math.degrees(cases[i][11]),2))
            if args.mode=='roll':
                row['roll_error']=cases[i][-1]['roll_error']
            if not i:
                w=csv.DictWriter(f,fieldnames=list(row))
                w.writeheader()
            w.writerow(row)
            f.flush()
            passed+=row['ok']
    print('Passed',passed,'of',len(cases))
