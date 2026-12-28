"""R40 long-leg and mixed stop positions, 700 ms passive window for both builds.
Individual joint limits change only for the mechanical stop sensitivity cases.
"""
import argparse,csv
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor
from verify_full_r39 import host,leg,rise

def jobs(dll,mode):
    for side in (1,-1):
        for profile in ('floor','stiff'):
            def case(left,right,noise,limits=None,bias=(0,0,0,0)):
                l,a=leg(*left)
                r,b=leg(*right)
                errors=bias if side>0 else (bias[1],bias[0],bias[3],bias[2])
                cfg=dict(noise=noise,left=left,right=right,qerr=errors,limits=limits,low_ticks=350)
                return dll,side,l,1,.6,0.,0.,0,profile,a,r,b,cfg
            if mode=='travel':
                for hi in (84.13826,89.,91.,93.5):
                    for lo in (26.743018,22.,19.,16.5):
                        for noise in ('still','bank5','bank-5'):
                            yield case((hi,lo),(hi,lo),noise,(hi,lo))
            if mode=='long':
                for lo in (22.,20.,18.,16.5):
                    for other in ((lo,lo),(34,34),(73,73)):
                        for noise in ('still','bank5','bank-5'):
                            yield case((lo,lo),other,noise,(84.13826,lo))
            if mode=='mixed':
                for other in ((20,20),(35,35),(70,33),(82,44),(62,55),(90,21),(74,74)):
                    for left,right in (((91,19),other),(other,(91,19))):
                        for noise in ('still','bank3','bank-3'):
                            yield case(left,right,noise,(91,19))
            if mode=='pose':
                for q in ((84.13,26.75),(26.75,26.75),(75,29)):
                    for noise in ('bank6.5','bank-6.5','bank8','bank-8','slope3.5','slope-3.5','slope5','slope-5'):
                        bias=(2,-2,2,-2) if q[0]>50 else (-2,-2,-2,-2)
                        yield case(q,q,noise,bias=bias)
            if mode=='bias':
                for q in ((84.13,26.75),(26.75,26.75)):
                    for bias in ((5,-5,5,-5),(6,-6,6,-6),(0,-6,0,-6),(5,-5,0,0),(0,0,6,-6),(0,-8,0,-8)):
                        if q[0]<50:bias=tuple(-abs(x) for x in bias)
                        yield case(q,q,'still',bias=bias)


def trial(job):
    limits=job[-1]['limits']
    if not limits:return rise.run(job)
    old=rise.plant.STOP_DEG
    try:
        rise.plant.STOP_DEG=(90.-limits[0],90.-limits[1])
        return rise.run(job)
    finally:rise.plant.STOP_DEG=old


if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('--src',type=Path,required=True)
    ap.add_argument('--out',type=Path,required=True)
    ap.add_argument('--mode',choices=('travel','long','mixed','pose','bias'),required=True)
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
