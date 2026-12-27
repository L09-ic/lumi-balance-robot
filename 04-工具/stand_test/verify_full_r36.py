"""R36 stationary front recovery and low-throttle squat checks on host firmware."""
import argparse, csv
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import verify_full_r26 as rise
import verify_full_r29 as jump
host=rise.host


def jobs(dll,mode):
    if mode in ('front','still'):
        for leg,other in [((.106,0.),(.106,0.)),((.20,0.),(.106,0.)),((.135,0.),(.165,0.)),
                          ((.158,-.36),(.106,0.)),((.159,-.35),(.145,.28)),((.158,-.36),(.158,-.36))]:
            for left,right in ((leg,other),(other,leg)) if leg!=other else ((leg,other),):
                noises=('bank5.2','bank-5.2','bank7.8','bank-7.8','slope1.6','slope-1.6') if mode=='front' else (
                    'briefHip','briefRate','briefZ','smallStick','bothHip')
                for noise in noises:
                    for profile in ('floor','stiff'):
                        yield (dll,1,left[0],1,.6,0.,0.,0,profile,left[1],right[0],right[1],dict(noise=noise))
    if mode=='slow':
        for speed in (.08,.15,.25,.40,.60,.80):
            for drag in (0,1):
                for com in (-.008,-.006,0.,.006,.008):
                    for lag,tau in ((4,6),(6,8),(8,9)):
                        yield dll,dict(speed=speed,drag=drag,com=com,lag=lag,tau=tau,measure=True)
    if mode=='squat':
        for speed in (.10,.25,.45,.70):
            for drag in (0,1):
                for perturb in ('ripple36','gyro36','wheel36','rc36','stick36','hip36'):
                    for lag,tau in ((4,6),(6,8)):
                        yield dll,dict(speed=speed,drag=drag,perturb=perturb,at=160,lag=lag,tau=tau,measure=True)
    if mode=='ramp':
        for speed in (.25,.45,.65,.85,1.):
            for drag in (0,1):
                for runup in (.60,1.,1.5,2.,2.5):
                    for lag,tau in ((4,6),(6,8)):
                        yield dll,dict(speed=speed,drag=drag,runup=runup,lag=lag,tau=tau,measure=True)


if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('--src',type=Path,required=True)
    ap.add_argument('--out',type=Path,required=True)
    ap.add_argument('--mode',choices=('front','still','slow','squat','ramp'),required=True)
    ap.add_argument('--workers',type=int,default=8)
    args=ap.parse_args()
    path=args.out.resolve()
    path.mkdir(parents=True,exist_ok=False)
    host.FULL_USER=args.src.resolve()
    cases=list(jobs(host.build_full(path),args.mode))
    fallen=args.mode in ('front','still')
    with ProcessPoolExecutor(args.workers) as pool,(path/'summary.csv').open('w',newline='') as f:
        passed=0
        for i,row in enumerate(pool.map(rise.run if fallen else jump.trial,cases)):
            if fallen:
                row.update(noise=cases[i][-1]['noise'],right=cases[i][-3],sweepR=cases[i][-2])
            if args.mode=='ramp':row['runup']=cases[i][1]['runup']
            if not i:
                writer=csv.DictWriter(f,fieldnames=row.keys())
                writer.writeheader()
            writer.writerow(row)
            f.flush()
            passed+=row['ok']
    print(args.mode,passed,'of',len(cases))
