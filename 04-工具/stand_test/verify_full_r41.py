"""Compare R40/R41 on wheel run-on, weight shifts and uneven starting poses.
Uses the existing 4 s R26 controller/plant and acceptance criteria.
"""
import argparse, csv
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor
from verify_full_r32 import host,rise
from verify_full_r39 import leg,pair

def jobs(dll,mode):
    for direction in (1,-1):
        if mode=='runon':
            for profile in ('floor','quick','delay','stiff'):
                for mu in (.5,.8):
                    for com in (-.006,.006,.014):
                        for impulse in (0.,.40,.80,1.20):
                            yield dll,direction,.106,1,mu,com*direction,1.2,0,profile,dict(surge=impulse*direction)
        elif mode=='weight':
            for profile in ('floor','quick','coast','delay','wheel','stiff'):
                for com in (-.018,-.012,-.006,0.,.006,.012,.018):
                    for drag in (0,1):
                        for mu in (.45,.75):
                            yield dll,direction,.106,drag,mu,com*direction,1.2,0,profile
        elif mode=='feedback':
            for profile in ('floor','quick','delay','stiff'):
                for com in (-.008,0.,.008):
                    for q in (pair,(26.75,26.75)):
                        l,a=leg(*q)
                        for phase in (0,5):
                            yield dll,direction,l,1,.6,com*direction,0.,0,profile,a,l,a,dict(
                                noise='drive'+str(phase),low_ticks=350,horizon=3500)
        elif mode=='pose':
            for profile in ('floor','quick','delay','stiff'):
                for com in (-.012,0.,.012):
                    for left,right in ((pair,pair),((26.75,26.75),(26.75,26.75)),(pair,(70,70)),((32,32),(43,38))):
                        l,a=leg(*left)
                        r,b=leg(*right)
                        for noise in ('still','bank5','bank-5'):
                            yield dll,direction,l,1,.6,com*direction,0.,0,profile,a,r,b,dict(noise=noise,low_ticks=350)

if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('--src',type=Path,required=True)
    ap.add_argument('--out',type=Path,required=True)
    ap.add_argument('--mode',choices=('runon','weight','pose','feedback'),required=True)
    ap.add_argument('--workers',type=int,default=10)
    args=ap.parse_args()
    path=args.out.resolve()
    path.mkdir(parents=True,exist_ok=False)
    host.FULL_USER=args.src.resolve()
    cases=list(jobs(host.build_full(path),args.mode))
    with ProcessPoolExecutor(args.workers) as pool,(path/'summary.csv').open('w',newline='') as f:
        passed=0
        for i,row in enumerate(pool.map(rise.run,cases)):
            task=cases[i]
            row['case']=i
            if args.mode in ('pose','feedback'):
                row.update(right_length=task[10],right_angle=task[11],noise=task[-1]['noise'])
            if not i:
                writer=csv.DictWriter(f,fieldnames=row.keys())
                writer.writeheader()
            writer.writerow(row)
            f.flush()
            passed+=row['ok']
    print(args.mode,passed,'of',len(cases))
