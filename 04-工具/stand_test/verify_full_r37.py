"""R37 additional front fixtures. Reuse the R26 scoring and plant unchanged."""
import argparse, csv
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import verify_full_r26 as rise
host=rise.host


def jobs(dll):
    for leg in ((.157,-.36),(.16,-.35),(.162,-.34),(.158,-.36)):
        for left,right in ((leg,leg),(leg,(.106,0.)),((.106,0.),leg)):
            for noise in ('bank6','bank-6','bank8.2','bank-8.2','slope1.2','slope-1.2','slope1.59'):
                for profile in ('floor','stiff'):
                    yield (dll,1,left[0],1,.6,0.,0.,0,profile,left[1],right[0],right[1],dict(noise=noise))


if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('--src',type=Path,required=True)
    ap.add_argument('--out',type=Path,required=True)
    ap.add_argument('--workers',type=int,default=8)
    args=ap.parse_args()
    path=args.out.resolve()
    path.mkdir(parents=True,exist_ok=False)
    host.FULL_USER=args.src.resolve()
    cases=list(jobs(host.build_full(path)))
    with ProcessPoolExecutor(args.workers) as pool,(path/'summary.csv').open('w',newline='') as f:
        passed=0
        for i,row in enumerate(pool.map(rise.run,cases)):
            row.update(noise=cases[i][-1]['noise'],right=cases[i][-3],sweepR=cases[i][-2])
            if not i:
                writer=csv.DictWriter(f,fieldnames=row.keys())
                writer.writeheader()
            writer.writerow(row)
            f.flush()
            passed+=row['ok']
    print('boundary',passed,'of',len(cases))
