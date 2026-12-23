"""Standalone VMC firmware. Run with the wheel_sim Python environment."""
import ctypes as ct
import os, shutil, subprocess, sys, tempfile, math, re
from pathlib import Path
import numpy as np
from collections import deque

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent/"wheel_sim"/"contact"))
from plant import model, mj, inverse, HIP_NAMES
from control import kinematics

FW=HERE.parents[1]/"03-固件工程"
WAIT_RC,CHECK,POSE,LOW,READY,ACK,RUN,STOP,DONE,FAULT=range(10)
F=ct.c_float
raw=np.array([33737,31646,31660,33745])
HOME=(raw*25/65535-12.5)*[1,1,-1,-1]

def build(tmp, *, baseline=False):
    gcc=os.environ.get("CC") or shutil.which("gcc") or r"E:\app\dev c++\Dev-Cpp\MinGW64\bin\gcc.exe"
    env=os.environ.copy()
    env.update(TMP=str(tmp),TEMP=str(tmp),TMPDIR=str(tmp))
    env["PATH"]=str(Path(gcc).parent)+os.pathsep+env["PATH"]
    for f in [*(FW/"VMC_Bench"/"User").glob("*.[ch]"),*HERE.glob("*.h"),
              HERE/"vmc_replay.c", FW/"Stand_Balance"/"User"/"main.h"]:
        shutil.copy(f,tmp)
    for f in ("Bsp/ws2812.c","Bsp/ws2812.h","Core/Inc/demo_config.h"):
        shutil.copy(FW/"battery-ws2812-demo"/f,tmp)
    if baseline:
        # Only change the temporary host build to reproduce the previous 12 N cap.
        header=tmp/"bench.h"
        src=header.read_text(encoding="utf8")
        assert src.count("#define PULL_LIMIT_N 13.0f")==1
        header.write_text(src.replace("#define PULL_LIMIT_N 13.0f","#define PULL_LIMIT_N 12.0f"),encoding="utf8")
    subprocess.run([gcc,"-std=c99","-Wall","-Wextra","-Werror","-O2","-shared","-I.",
                    "vmc.c","vmc_replay.c","-o","vmc.dll","-lm"],cwd=tmp,check=True,env=env)

def geometry(lib):
    for a,e in np.random.default_rng(124).uniform(19,35,(60,2)):
        q=np.deg2rad([a,-e])
        leg=(F*9)()
        assert lib.solve(leg,(F*8)(*q),0)
        ref=kinematics(*(q+math.pi/2))
        assert np.max(np.abs(np.array(leg[:6])-ref[:6]))<1e-5

def suspended(home):
    # No free joint, chassis on a rigid support. The observed hanging
    # angles serve as extension stops in this fixture model only.
    xml=model().replace("<freejoint/>","").replace('pos="0 0 .188"','pos="0 0 .45"')
    xml=re.sub(r"<keyframe>.*?</keyframe>","",xml)
    p=mj.MjModel.from_xml_string(xml)
    d=mj.MjData(p)
    for i,name in enumerate(HIP_NAMES):
        p.joint(name).range[i%2]=math.pi/2+home[i]
    for k,side in enumerate("LR"):
        l,b=kinematics(*(home[2*k:2*k+2]+math.pi/2))[:2]
        for name,q in zip(("A","Ak","E","Ek"),inverse(l,b)):
            d.joint(side+name).qpos[0]=q
    mj.mj_forward(p,d)
    assert max(abs(d.efc_pos[:6]))<1e-7
    return p,d

def test(lib,case):
    x=(F*8)(*HOME)
    out=(F*4)()
    def tick(ch=1800,err=0):
        return lib.tick(x,out,ch,err)
    for _ in range(180):
        assert tick() in [LOW,CHECK]
    if case in ("version","sign"):
        if case=="sign":
            x[0]*=-1
        for _ in range(300):
            st=tick(192,4 if case=="version" else 0)
            assert st not in [ACK,RUN,READY]
        assert st==(POSE if case=="sign" else CHECK)
        return
    for _ in range(99):
        assert tick(192)==LOW
    assert tick(192)==READY
    if case=="lost":
        assert tick(1800,1)==WAIT_RC
        assert tick()==LOW
        return
    assert tick()==ACK
    if case=="noack":
        for _ in range(3): st=tick(err=3)
        assert st==FAULT and lib.why()==3
        return
    if case in ("blocked","asymmetric"):
        for k in range(351):
            if case=="asymmetric" and k>=200:
                x[2]=HOME[2]+.054
                x[3]=HOME[3]-.054
            st=tick()
        assert st==FAULT and lib.why()==9
        assert not any(out) and lib.disable_count()==4
        assert tick()==FAULT and lib.off_status()==15
        assert all(lib.logged(i) for i in range(4))
        assert lib.half_ms(0)==-1 and lib.clipped_ticks(0)>0
        if case=="asymmetric":
            assert lib.half_ms(1)==400 and lib.clipped_ticks(1)==0
        else:
            assert lib.half_ms(1)==-1 and lib.clipped_ticks(1)>0
        return
    if case in ("release","flags","stale","moving","overtravel","nooff"):
        assert tick()==RUN
        if case in ("release","nooff"):
            assert tick(192)==STOP
            for _ in range(6): st=tick(192,3 if case=="nooff" else 0)
            assert st==(DONE if case=="release" else FAULT)
            if case=="release":
                for _ in range(300): assert tick()==DONE
                for _ in range(150): st=tick(192)  # refill 48 ms register cycle, then dwell
                assert st==READY and tick()==ACK
            else:
                assert lib.why()==6
                for _ in range(60): assert tick(192,3)==FAULT
                assert lib.disable_count()>=12 and lib.off_status()!=15
                assert not any(out)
            return
        if case=="moving": x[4]=3
        if case=="overtravel": x[0]+=0.2
        for _ in range(6):
            st=tick(err={"flags":2,"stale":3}.get(case,0))
        assert st==FAULT and lib.why()==dict(flags=1,stale=4,moving=5,overtravel=5)[case]
        return
    p,d=suspended(HOME)
    def read():
        x[:4]=[d.joint(n).qpos[0]-math.pi/2 for n in HIP_NAMES]
        x[4:]=[d.joint(n).qvel[0] for n in HIP_NAMES]
        return np.array([kinematics(*(np.array(x[i:i+2])+math.pi/2))[0] for i in (0,2)])
    initial=read()
    pull=np.zeros(2)
    effort=np.zeros(4)
    queue=deque([effort.copy() for _ in range(2)])
    peak=0.
    for k in range(900):
        st=tick()
        assert st==RUN,(case,k,st,lib.why(),list(x))
        queue.append(np.array(out))
        effort+=(queue.popleft()-effort)*(1-math.exp(-.002/.006))
        peak=max(peak,max(abs(np.array(out))))
        d.ctrl[[0,1,3,4]]=effort/p.actuator_gear[[0,1,3,4],0]
        for _ in range(4):
            mj.mj_step(p,d)
        length=read()
        pull=np.maximum(pull,initial-length)
    assert tick()==STOP and tick()==DONE and lib.off_status()==15
    for _ in range(300): assert tick()==DONE
    print("suspended mm: initial",initial*1000,"peak pull",pull*1000,
          "final",length*1000,"max Nm",peak)
    assert all(0<lib.half_ms(i)<700 and lib.clipped_ticks(i)==0 for i in range(2))
    assert [lib.bar_count(i) for i in range(2)]==[round(v*1000) for v in pull]
    assert min(pull)>.004 and max(pull)<.013 and max(abs(initial-length))<.002 and peak<.58

if __name__=="__main__":
    with tempfile.TemporaryDirectory() as folder:
        tmp=Path(folder)
        build(tmp)
        for case in ("stroke","version","sign","lost","noack","release","flags","stale","moving","overtravel","nooff","blocked","asymmetric"):
            name=tmp/(case+".dll")
            shutil.copy(tmp/"vmc.dll",name)
            lib=ct.CDLL(str(name))
            try:
                if case=="stroke": geometry(lib)
                test(lib,case)
            finally:
                if os.name=="nt":
                    import _ctypes
                    _ctypes.FreeLibrary(lib._handle)
    print("PASS: 60 Jacobians, full stroke, 12 interlock/rearm cases, joint-only CAN")
