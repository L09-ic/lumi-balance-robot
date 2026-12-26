"""Static release at a prescribed pose, plus COM / wheel traction sensitivity."""
import argparse,csv,math
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor
from verify_full_r26 import run,host,plant

def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--src',type=Path,nargs='+',required=True)
    ap.add_argument('--out',type=Path,required=True)
    ap.add_argument('--workers',type=int,default=9)
    ap.add_argument('--small',action='store_true')
    args=ap.parse_args()
    folder=args.out.resolve();folder.mkdir(parents=True,exist_ok=False)
    cases=[]
    for src in args.src:
        host.FULL_USER=src.resolve()
        dll=host.build_full(folder/src.name)
        for s in ([-1] if args.small else [1,-1]):
            if not args.small:
                for l in [.098,.106,.12,.135,.15,.165,.18,.195,.20,.209]:
                    for ang in [0,-.07,.07,-.14,.14,-.21,.21]:
                        q=plant.inverse(l,ang*s)
                        if all(26.75<abs(math.degrees(j))<84.13 for j in (q[0]-math.pi/2,q[2]-math.pi/2)):
                            cases.append((dll,s,l,1,.6,0.,0.,0,'floor',ang))
            for x in ([.01,.02] if args.small else [.0,.01,.02]):
                for mu in ([.35,.5] if args.small else [.3,.35,.5,.7]):
                    for profile in ['floor','wheel','load']:
                        cases.append((dll,s,.106,1,mu,x*s,1.2,0,profile))
    with ProcessPoolExecutor(args.workers) as pool,(folder/'summary.csv').open('w',newline='') as f:
        for i,row in enumerate(pool.map(run,cases)):
            if not i:
                w=csv.DictWriter(f,fieldnames=list(row));w.writeheader()
            w.writerow(row);f.flush()
    print('Completed',len(cases))
if __name__=='__main__':main()

