"""A/B jump disturbance fixtures for R29 and R30. No hardware IO."""
import argparse,csv
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor
from verify_full_r29 import host,trial

def cases():
    for speed in (0.,.5,-.5):
        for drag in (0,1):
            for kind,values in [('moment',(-5,-4,-3,3,4,5)),('fore',(-.15,-.10,.10,.15)),('slow',(12,16,20))]:
                for value in values:
                    yield dict(speed=speed,drag=drag,**{kind:value})
            for sign in (-1,1):
                yield dict(speed=speed,drag=drag,fore=.08*sign,moment=sign,available=7)
                yield dict(speed=speed,drag=drag,fore=.10*sign,moment=sign*2.)
            for limit in (6,7):
                yield dict(speed=speed,drag=drag,available=limit,slow=12)
def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--src',type=Path,required=True)
    ap.add_argument('--out',type=Path,required=True)
    ap.add_argument('--workers',type=int,default=8)
    args=ap.parse_args()
    path=args.out.resolve();path.mkdir(parents=True,exist_ok=False)
    host.FULL_USER=args.src.resolve()
    dll=host.build_full(path)
    jobs=[(dll,opt) for opt in cases()]
    with ProcessPoolExecutor(args.workers) as pool,(path/'summary.csv').open('w',newline='') as f:
        passed=0
        for i,row in enumerate(pool.map(trial,jobs)):
            if not i:w=csv.DictWriter(f,fieldnames=list(row));w.writeheader()
            w.writerow(row);f.flush()
            passed+=row["ok"]
    print('Passed',passed,'of',len(jobs))
if __name__=='__main__':main()
