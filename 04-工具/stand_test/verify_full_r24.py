"""R24 square-step replay using the production controller and the terrain plant.

Use --list R24_Build/validation/cases.csv for the frozen matrix. The observer
only reads simulated geometry to timestamp cresting and schedule stick release.
The firmware receives no terrain or future-event information. Distances following
'coast' are mm before the edge. Delays following 'off' are 2 ms ticks after both
wheels crest. 'hold' and 'drive' centre at 8.8 s and 12 s respectively.

A nonempty failed field records a simulation assertion. A row may also miss
the stricter completion criteria without a fault, e.g. stopping before the edge.
"""
import argparse,csv,math,tempfile
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor
import numpy as np
import verify_full_terrain as sim
host=sim.host

def build(src,work):
    host.FULL_USER=src.resolve()
    dll=host.build_full(work)
    p=dll.parent/'replay_full.c'
    catch='bal.catch_ticks' if 'catch_ticks' in (src/'stand.h').read_text(encoding='utf8') else '0'
    with p.open('a',encoding='utf8') as f:
        f.write("""
int mode_curb(void){return bal.curb;}
int age_impact(void){return bal.impact;}
int mode_catch(void){return """+catch+""";}
int mode_block(void){return bal.wheel_block+2*bal.body_hit;}
int age_drop(void){return bal.drop_ticks;}
""")
    defs=host.FULL_DEFINES+[f"-DFIXED_R{i}" for i in (31,32,33,35,36,37,38,39,40,41)]
    host.run_gcc(host.find_gcc(),dll.parent,['-std=c99','-Wall','-Wextra','-Werror','-O2','-shared',*defs,'-I.','replay_full.c','-o',dll.name,'-lm'])
    return dll

def run(task):
    dll,tag,case,folder,keep=task
    height,raw,drag,mu,action,edge,angle=case
    slope=math.tan(math.radians(angle))
    name=f'h{height}_c{raw}_d{drag}_m{mu}_{action}_x{edge}_a{angle}'
    events={1700:(raw,992,992),4400:sim.idle}
    if action=='drive':events={1700:(raw,992,992),6000:sim.idle}
    # Columns 0..27 are terrain rows. Append trailing wheel x, lower wheel z,
    # curb, impact, catch, wall flags, drop, pitch rate and six motor requests.
    data=[];fail=''; stops_ms=0; fault=''; release=-1
    with tempfile.TemporaryDirectory(dir=folder) as td:
        ctx=host.Context(Path(td),dll,None,None,None,None)
        try:
            lib=ctx.fresh_full()
            def record(row,d,tires,out,a,stops):
                nonlocal stops_ms, release
                if row[0]<3.4: return
                x=min(d.geom_xpos[i,0]+slope*d.geom_xpos[i,1] for i in tires)
                z=min(d.geom_xpos[i,2] for i in tires)
                data.append(row+[x,z,lib.mode_curb(),lib.age_impact(),lib.mode_catch(),lib.mode_block(),lib.age_drop(),a[15],*out])
                if action.startswith('coast') and x>edge-int(action[5:])/1000 and len(events)==2:
                    events[round(row[0]*500)+1]=sim.idle
                if x>edge+.005 and z>.068+height*.001-.005 and release==-1:
                    release=round(row[0]*500)
                    if action.startswith('off'):events[release+int(action[3:])]=sim.idle
                stops_ms=stops.ms
            try:
                sim.simulate(lib,name,events,18 if action=="drive" else 14,step_mm=height,mu=mu,drag=drag,measure=True,filtered=True,kind='up',observe=record,wall_x=edge,up_angle=angle)
            except AssertionError as exc:
                fail=str(exc) or 'assertion'
                fault=lib.read_tolerant_why().decode(errors='replace') if lib.read_tolerant() else ''
        finally:ctx.unload()
    if not data:raise RuntimeError(f'{name}: {fail}')
    r=np.array(data)
    if keep:np.savez_compressed(folder/f'{tag}_{name}.npz',r=r)
    hits=np.flatnonzero(r[:,24])
    cut=release-1700 if release>=0 else len(r)-1
    post=r[cut:]; i=hits[0] if len(hits) else 0
    tilt=abs(r[:,3:5]).max();margin=r[:,5].min()
    yaw=abs(r[:,22]).max()
    # Keep the same stance, yaw and settling checks on both snapshots.
    safe=not fail and margin>0 and tilt<12 and not r[:800,24].any() and not r[-1,9] and np.ptp(r[-250:,12])<.008
    clear=release>=0 and r[-1,28]>edge
    passed=safe and clear and yaw<.50 and r[-1,24]==1 and r[:,27].max()>.7 and (action not in ('hold','drive') or r[-1,12]>edge+.60)
    result=dict(version=tag,case=name,step=height,edge=edge,angle=angle,ch2=raw,drag=drag,mu=mu,action=action,
        passed=int(passed),clear=int(clear),safe=int(safe),top=round(release/500,3) if release>=0 else '',
        end=r[-1,0],entry=round(r[max(0,i-4),23],4),hit_t=r[i,0],hits=int(r[-1,24]),curb=int(r[:,30].max()),block=int(r[:,25].max()),probe=int(r[:,33].max()),
        margin=round(margin,4),tilt=round(tilt,3),yaw=round(yaw,4),peak=round(r[:,27].max(),4),
        pitch_forward=round(post[:,3].max(),3),top_pitch=round(post[0,3],3),min_pitch=round(post[:,3].min(),3),post_pitch=round(abs(post[:,3]).max(),3),post_roll=round(abs(post[:,4]).max(),3),post_speed=round(post[:,23].max(),4),
        post_rate=round(abs(post[:,35]).max(),4),post_margin=round(post[:,5].min(),4),post_catch_ms=2*int(np.sum(post[:,32]>0)),drop=int(r[:,34].max()),
        x=round(r[-1,12],3),stops_ms=stops_ms,fault=fault,failed=fail)
    if release<0:
        for field in list(result):
            if field.startswith('post_') or field in ('pitch_forward','top_pitch','min_pitch'):
                result[field]=''
    if not len(hits):
        result.update(entry='',hit_t='')
    return result
def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--src',type=Path,nargs='+',required=True)
    ap.add_argument('--out',type=Path,required=True)
    ap.add_argument('--raw',type=int,nargs='+',default=[1140,1150,1175,1195,1225,1255,1300,1350,1450,1650,1811])
    ap.add_argument('--height',type=int,nargs='+',default=[30])
    ap.add_argument('--edge',nargs='+',type=float,default=[.9])
    ap.add_argument('--angle',nargs='+',type=int,default=[0])
    ap.add_argument('--mu',type=float,nargs='+',default=[.7])
    ap.add_argument('--action',nargs='+',default=['hold'])
    ap.add_argument('--drag',nargs='+',type=int,default=[0,1])
    ap.add_argument('--workers',type=int,default=11)
    ap.add_argument('--keep',action='store_true')
    ap.add_argument('--list',type=Path)
    args=ap.parse_args()
    out=args.out.resolve();out.mkdir(parents=True,exist_ok=False)
    cases=[(h,c,d,m,a,x,y) for h in args.height for c in args.raw for d in args.drag for m in args.mu for a in args.action for x in args.edge for y in args.angle]
    if args.list:
        with args.list.open(encoding='utf-8-sig') as f:
            cases=list(dict.fromkeys((int(z['step']),int(z['ch2']),int(z['drag']),float(z['mu']),z['action'],float(z.get('edge',.9)),int(z.get('angle',0))) for z in csv.DictReader(f)))
    tasks=[]
    for src in args.src:
        dll=build(src,out/src.name)
        tasks.extend((dll,src.name,c,out,args.keep) for c in cases)
    with ProcessPoolExecutor(args.workers) as pool,(out/'summary.csv').open('w',newline='') as f:
        for i,row in enumerate(pool.map(run,tasks)):
            if not i:
                w=csv.DictWriter(f,fieldnames=row);w.writeheader()
            w.writerow(row);f.flush()
    print('Completed',len(tasks))
if __name__=='__main__':main()

