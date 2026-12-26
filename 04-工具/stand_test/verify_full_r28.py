"""CH6 qualification and realignment after resting on both idlers and one tire.
Each side has an independent length and sagittal angle. Start from a held
static fixture, then release at the enable acknowledgement, as in R27.
"""
import csv,argparse,math as m
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor
from verify_full_r26 import host,run,plant

def poses():
    lengths=(.095,.106,.12,.135,.15,.165,.18,.195,.205,.212)
    for i,left in enumerate(lengths):
        for right in lengths[:i]:
            yield left,0.,right,0.
    for left,right in ((.120,.15),(.135,.135),(.15,.165),(.165,.18),(.18,.18),(.165,.165)):
        for a,b in ((.12,-.12),(-.12,.12),(.18,0.),(-.18,0.),(.18,-.18),(-.18,.18)):
            yield left,a,right,b

def varied():
    import random
    rng=random.Random(28)
    def leg():
        while True:
            l=round(rng.uniform(.093,.213),4)
            a=round(rng.uniform(-.36,.36),4)
            if all(26.75<abs(m.degrees(q-m.pi/2))<84.13 for q in plant.inverse(l,a)[::2]):
                return l,a
    for _ in range(64):
        yield *leg(),*leg()

def trial(task):
    dll,s,l,a,r,b,profile=task
    row=run((dll,s,l,1,.60,0.,0.,0,profile,a,r,b))
    row.update(right=r,right_angle=round(m.degrees(b),2),
               admitted=int('2' in row['seq'].split('-')))
    return row

def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--src',type=Path,nargs='+',required=True)
    ap.add_argument('--out',type=Path,required=True)
    ap.add_argument('--workers',type=int,default=9)
    ap.add_argument('--profile',nargs='+',default=['floor'])
    ap.add_argument('--varied',action='store_true')
    args=ap.parse_args()
    folder=args.out.resolve();folder.mkdir(parents=True,exist_ok=False)
    cases=[]
    for src in args.src:
        host.FULL_USER=src.resolve()
        dll=host.build_full(folder/src.name)
        for s in (1,-1):
            for left,a,right,b in (varied() if args.varied else poses()):
                if not all(26.75 < abs(m.degrees(q-m.pi/2)) < 84.13
                           for ll,aa in ((left,a),(right,b)) for q in plant.inverse(ll,aa*s)[::2]): continue
                for profile in args.profile:
                    cases.append((dll,s,left,a,right,b,profile))
                    cases.append((dll,s,right,b,left,a,profile))
    with ProcessPoolExecutor(args.workers) as pool,(folder/'summary.csv').open('w',newline='') as f:
        for i,row in enumerate(pool.map(trial,dict.fromkeys(cases))):
            if not i:
                w=csv.DictWriter(f,fieldnames=list(row));w.writeheader()
            w.writerow(row);f.flush()
    print('Completed',len(set(cases)))
if __name__=='__main__':main()

