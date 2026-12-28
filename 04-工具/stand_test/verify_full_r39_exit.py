"""Verify the R39 one-attempt stationary reference clears on pilot input.
Instrument only a temporary copy of stand.c. Use the usual closed-loop plant.
"""
import argparse
import csv
import shutil
import tempfile
from pathlib import Path
from verify_full_r39 import host, jobs, trial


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
                capture.append((state,lib.test_reference()/host.DEG))
            return state
        lib.run_tick=run
        return lib
    host.Context.fresh_full=wrap
    try:
        r=trial(job)
    finally:
        host.Context.fresh_full=original
    assert len(capture)==2000 and all(s==host.HOLD for s,_ in capture[1200:]),r
    before=abs(capture[1299][1])
    if job[-1]['mode']=='stops':assert not before
    else:assert 1.1<before<1.96,(before,r)
    values=[abs(x) for s,x in capture[1299:]]
    assert all(-1e-6<=a-b<=.012 for a,b in zip(values,values[1:]))
    assert all(x==0 for x in values[250:])
    assert not r['tol'] and not r['stops']
    return round(before,3),next(i*2 for i,x in enumerate(values) if x==0),r['reason']


if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('--src',type=Path,required=True)
    ap.add_argument('--csv',type=Path,required=True)
    args=ap.parse_args()
    with tempfile.TemporaryDirectory() as td,args.csv.open('w',newline='') as f:
        src=Path(td)/'User'
        shutil.copytree(args.src,src)
        with (src/'stand.c').open('a') as c:
            c.write('\nfloat test_reference(void){return bal.rise_bias;}\n')
        host.FULL_USER=src.resolve()
        dll=host.build_full(Path(td))
        wr=csv.writer(f)
        wr.writerow(['mode','side','profile','channel','before_deg','exit_ms','state'])
        count=0
        for mode in ('photo','stops'):
            for job in jobs(dll,mode):
                cfg=job[-1]
                if mode=='photo' and tuple(map(abs,cfg['qerr']))!=(3,3,3,3):continue
                if mode=='stops' and (cfg['left']!=(87.5,23.) or cfg['noise']!='still'):continue
                for channel in (2,3,4):
                    wr.writerow([mode,job[1],job[8],channel,*exercise(job,channel)])
                    count+=1
    assert count==24
    print('PASS',count,'R39 pilot transitions')
