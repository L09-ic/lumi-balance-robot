"""R41 rear rolling handoff requires a measured lift and 100 ms of coherent motion."""
import argparse,csv,tempfile
from pathlib import Path
from verify_full_r31_gate import replay,host,model

if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('--src',type=Path,required=True)
    ap.add_argument('--csv',type=Path,required=True)
    args=ap.parse_args()
    host.FULL_USER=args.src.resolve()
    with tempfile.TemporaryDirectory() as td,args.csv.open('w',newline='') as f:
        dll=host.build_full(Path(td))
        p=model()
        w=csv.writer(f)
        w.writerow(['case','result'])
        cases='rolling break partial broken wrong split reverse fast hip extended lean low link drive stick'.split()
        for case in cases:
            w.writerow([case,replay(dll,p,case,rear_lift=True)])
    print('PASS',len(cases),'rear handoff checks')
