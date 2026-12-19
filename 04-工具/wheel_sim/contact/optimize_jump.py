"""Deterministic level-ground MuJoCo sweep. No commands to real hardware."""
if __name__=='__main__':
    from runtime import use_project_env
    use_project_env()
import os
os.environ['OPENBLAS_NUM_THREADS']='1'
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace,asdict
from itertools import product
import csv
import sys
from bench import RESULT
from interactive import Simulation, HIP, RPM
from leap import Profile

def run(pair):
    p,short,*test=pair
    lag,tau,skew,inertia=test[0] if test else (4,6,0,0)
    s=Simulation(lag_ms=lag,tau_ms=tau)
    if inertia:
        s.inertia=inertia
        s.reset()
    s.jump(p)
    s.ctrl.skew=skew
    rpm=0.
    lo=hi=120.
    for i in range(420 if short else 935):
        s.step()
        if s.error or s.stops.hits:break
        lo=min(lo,*s.state[5:7])
        hi=max(hi,*s.state[5:7])
        rpm=max(rpm,max(abs(s.d.qvel[s.dofs[HIP]]))*RPM)
    ok=not (s.error or s.stops.hits) and rpm<232 and s.air_ms>=20 and s.peak<10
    if not short:
        ok=ok and s.landed_at is not None and s.rebound<1 and all(
            max(map(abs,row[1:4]))<1 and abs(row[4])<.04 and
            max(abs(v-120) for v in row[5:7])<2 and row[7]>1
            for row in list(s.telemetry)[-150:])
    return dict(**asdict(p),gap_mm=s.jump_gap,air_ms=s.air_ms,impact_N=s.landing_peak,
                min_mm=lo,max_mm=hi,rpm=rpm,hip_Nm=s.hip_peak,tilt_deg=s.peak,rebound_mm=s.rebound,
                status='ok' if ok else s.error or ('stop' if s.stops.hits else 'unstable'))

def sweep(pool,stage,params,short=False):
    rows=list(pool.map(run,((p,short) for p in params),chunksize=3))
    rows.sort(key=lambda r:(r['status']!='ok',-r['gap_mm'],r['impact_N']))
    with (RESULT/('leap_'+stage+'.csv')).open('w',newline='',encoding='utf-8-sig') as f:
        writer=csv.DictWriter(f,fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)
    keep=[r for r in rows if r['status']=='ok']
    print(stage,len(keep),'/',len(rows),keep[:1],flush=True)
    return keep

def profile(row):
    return Profile(**{k:row[k] for k in asdict(Profile())})

def launches():
    for c,f,ms,(k,d,t) in product((94,96,98),(180,260,360),(48,50,52,54,56),
            [(720,35,94),(900,38,94),(1100,40,94),(1200,45,94),(850,42,92),(950,44,94),(1050,38,100)]):
        yield Profile(c,f,ms,t,k,d,226,170,90,346,64,24)

def refine():
    for c,f,ms in product(range(94,105),(210,230,250,270,290,310,330,350,370),(50,52,54)):
        yield Profile(c,f,ms,94,1100,40,226,170,90,346,64,24)

def landings(p):
    for e,r,span in [(220,170,92),(222,180,86),(232,170,100),(238,178,82),(224,174,74)]:
        for t,pull,width in product(range(330,363,4),(50,72,94),(18,24,30)):
            yield replace(p,extend=e,ready=r,span=span,cushion=t,pull=pull,width=width)

def cushion(p):
    for t,w,f in product(range(p.cushion-8,p.cushion+9,2),range(14,25,2),(90,105,120,135)):
        yield replace(p,cushion=t,width=w,pull=f)

def margin():
    for ms,tuck in [(52,98),(50,100),(48,100)]:
        for e,r,span in [(212,170,84),(218,176,88),(220,164,94),(216,180,76)]:
            for t,f,w in product(range(322+6*(ms-48),355+6*(ms-48),4),(78,108),(16,22)):
                yield Profile(96,360,ms,tuck,1100,40,e,r,span,t,f,w,compensate=True)

def precision():
    for e,r,span in [(218,176,88),(216,174,88),(214,172,86),(212,170,84)]:
        for t,f,w in product(range(348,359,2),(80,92,104,116),(16,18,20,22)):
            yield Profile(96,360,52,98,1100,40,e,r,span,t,f,w,compensate=True)

def robustness(pool,stage='margin'):
    params=list(margin() if stage=='margin' else precision())
    trials=sweep(pool,stage,params)
    selected=[profile(r) for ms in (48,50,52) for r in
              sorted([r for r in trials if r['pulse']==ms],key=lambda x:x['impact_N'])[:(18 if stage=='margin' else 36)]]
    tests=[(4,6,0,1e-5),(2,6,0,0),(6,6,0,0),(4,6,.02,0),(4,5,0,0),(4,7,0,0),(4,6,0,0),
           (4,6,0,1e-6),(4,6,0,5e-6),(4,6,0,3e-6)]
    rows=[]
    for p in selected:
        rows.append(dict(**asdict(p)))
    for i,test in enumerate(tests):
        for r,trial in zip(rows,pool.map(run,((p,False,test) for p in selected))):
            r['condition'+str(i)]=trial['impact_N'] if trial['status']=='ok' else trial['status']
    for r in rows:
        impacts=[v for k,v in r.items() if k.startswith('condition') and not isinstance(v,str)]
        r.update(passed=len(impacts),worst_N=max(impacts,default=0))
    rows.sort(key=lambda r:(-r['passed'],r['worst_N']>500,-r['pulse'],r['worst_N']))
    with (RESULT/('leap_robust_'+stage+'.csv')).open('w',newline='',encoding='utf-8-sig') as f:
        writer=csv.DictWriter(f,fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)
    print(rows[:1])

if __name__=='__main__':
    with ProcessPoolExecutor(max_workers=8) as pool:
        if '--precision' in sys.argv:
            robustness(pool,'precision')
            sys.exit()
        winners=sweep(pool,'launch',launches(),True)+sweep(pool,'refine',refine(),True)
        best=profile(max(winners,key=lambda r:r['gap_mm']))
        results=sweep(pool,'landing',landings(best))
        sweep(pool,'cushion',cushion(profile(results[0])))
        robustness(pool)
        robustness(pool,'precision')
