from pathlib import Path
import shutil,sys,csv,os
root=Path(__file__).resolve().parent
sys.path.insert(0,str(Path('04-工具/stand_test').resolve()))
import verify_full_r22_detail as q
from concurrent.futures import ProcessPoolExecutor
def mod(path,key,to):
 x=path.read_text(encoding='utf-8')
 assert x.count(key)==1,key
 path.write_text(x.replace(key,to),encoding='utf-8')
def design(label,cap,p=1,vel=1):
 u=root/label
 shutil.copytree(root/'R22_User',u)
 mod(u/'stand.h','int slow_hit, blocked, wheel_block, body_hit;', '''int slow_hit, blocked, wheel_block, body_hit;
    unsigned catch_ticks;''')
 mod(u/'stand.h','return impact_drive(b) || edge_drive(b);','return impact_drive(b) || edge_drive(b) || b->catch_ticks;')
 mod(u/'balance.c','    /* Recover leg swing relative',f'''    if (b->catch_ticks) --b->catch_ticks;
    if (starting || b->impact || b->drop_ticks || b->blocked ||
        fabsf(b->leg_cmd-.150f)>=.010f || fabsf(b->leg_rate)>=.005f ||
        fabsf(b->turn_cmd)>=.05f || fabsf(b->speed_cmd)>=1.20f ||
        (b->motion_used && fabsf(b->stick_speed-b->speed_cmd)>.08f))
        b->catch_ticks=0;
    else if ((fabsf(theta)>.055f || fabsf(rate)>1.0f || fabsf(a->pitch)>.08f) &&
             (fabsf(b->speed-b->speed_cmd)>.14f || fabsf(rate)>1.8f))
        b->catch_ticks=180;
    if (b->catch_ticks) {{
        x[2]*={p:.3f}f;
        x[3]*={vel:.3f}f;
    }}
    /* Recover leg swing relative''')
 mod(u/'balance.c','if (i%3==2 && wheel_recovery(b)) continue;',f'''if (i%3==2 && wheel_recovery(b)) {{
            if (b->catch_ticks) out[i]=limit(out[i],{cap:.3f}f);
            continue;
        }}''')
 return u

def run(t):
    q.np.savetxt=lambda *a,**kw: None
    return q.trial(t)
def batch(path,candidates,cases,fn=run):
 path.mkdir(parents=True,exist_ok=False)
 tasks=[]
 for label,u in candidates:
    q.HOST.FULL_USER=u.resolve()
    dll=q.instrumented_build(path/label)
    tasks.extend((dll,label,c,path.resolve(),False) for c in cases)
 with ProcessPoolExecutor(12) as pool:
    rows=list(pool.map(fn,tasks))
 with (path/'summary.csv').open('w',newline='') as fp:
    w=csv.DictWriter(fp,fieldnames=rows[0]);w.writeheader();w.writerows(rows)
 for r in rows:
    print(r['version'],r['case'],round(r['pitch_peak'],2),round(r['hip_margin'],2),round(r['end_speed'],2),round(r['max_forward_m'],2),str(r['recovery_s'])[:5],r['failed'][:100],flush=True)
if __name__=='__main__':
 cases=[('S'+str(v)+'_'+str(j),'push',{},9,0,0,0,(2500,50,0,v*j)) for j in [3,4,5] for v in [1,-1]]
 candidates=[(k,design(k,*params)) for k,params in [('A',(.86,)),('B',(1.15,)),('C',(1.5,)),('D',(1.05,.2,.7)),('E',(1.05,.1,1)),('F',(.85,.1,.55))]]
 batch(root/'validation/test1',candidates,cases)

