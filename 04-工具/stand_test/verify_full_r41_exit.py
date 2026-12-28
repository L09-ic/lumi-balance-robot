"""Check transition out of early station keeping on a pilot command after a loaded rise."""
import argparse,csv,shutil,tempfile
from pathlib import Path
from verify_full_r41 import jobs,host,rise


def exercise(job,channel):
    capture=[]
    original=host.Context.fresh_full
    def wrap(ctx):
        lib=original(ctx)
        tick=lib.run_tick
        lib.test_reference.restype=host.F
        def run(s,out,sw,cmd,err):
            k=len(capture)
            if k==1300:lib.rc_set(channel,1150)
            if k==1600:lib.rc_set(channel,992)
            state=tick(s,out,sw,cmd,err)
            if sw==host.HIGH:
                capture.append((state,lib.test_hold(),lib.test_reference()/host.DEG))
            return state
        lib.run_tick=run
        return lib
    host.Context.fresh_full=wrap
    try:
        r=rise.run(job)
    finally:
        host.Context.fresh_full=original
    assert len(capture)==2000 and all(s==host.HOLD for s,_,_ in capture[1200:]),r
    assert capture[1299][1] and all(not x for _,x,_ in capture[1310:]),r
    b=[abs(x) for _,_,x in capture[1299:]]
    assert b[0]<=2.5001 and all(-1.e-6<=x-y<=.012 for x,y in zip(b,b[1:]))
    assert all(x==0 for x in b[250:])
    assert not r['tol'] and not r['stops'],r
    return round(b[0],3),next(i*2 for i,x in enumerate(b) if not x),r['reason']


if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('--src',type=Path,required=True)
    ap.add_argument('--csv',type=Path,required=True)
    args=ap.parse_args()
    with tempfile.TemporaryDirectory() as td,args.csv.open('w',newline='') as f:
        src=Path(td)/'User'
        shutil.copytree(args.src,src)
        with (src/'stand.c').open('a') as c:
            c.write('\nfloat test_reference(void){return bal.rise_bias;}\nint test_hold(void){return bal.rise_hold;}\n')
        host.FULL_USER=src.resolve()
        dll=host.build_full(Path(td))
        wr=csv.writer(f)
        wr.writerow(['case','side','profile','channel','before_deg','clear_ms','state'])
        cases=list(jobs(dll,'pose'))
        selected=(24,27,60,63,168,171,204,207)
        for i in selected:
            for channel in (2,3,4):
                wr.writerow([i,cases[i][1],cases[i][8],channel,*exercise(cases[i],channel)])
        print('PASS',len(selected)*3,'loaded transitions')
