"""Exercise R23 push-mode safety paths in host replay, no device I/O."""
from pathlib import Path
import tempfile
import verify_full_state as host

def run(ctx):
    for sign in (1,-1):
        for event in ("CH6","SBUS","STOP","IMU","LEGS","release"):
            rig,lib=host._enter_hold(ctx)
            rig.s[12]=sign*.14
            rig.s[8]=rig.s[11]=sign*14.
            rig.tick(8,host.HIGH)
            peak=max(abs(rig.out[2]),abs(rig.out[5]))
            assert .70 < peak <= 1.153, (sign,peak,list(rig.out))
            assert lib.read_tolerant()==0
            if event in ("CH6","SBUS","STOP"):
                state=rig.one(host.LOW if event=="CH6" else host.HIGH,
                              err=46 if event=="SBUS" else host.ERR,cmd=int(event=="STOP"))
                assert state==host.TRIPPED and not any(rig.out),(event,rig.status())
            elif event in ("IMU","LEGS"):
                if event=="LEGS": rig.s[0]=85*host.DEG
                rig.one(host.HIGH,err=5 if event=="IMU" else host.ERR)
                assert lib.read_tolerant()==1
                host.assert_caps(lib,rig.out,event)
            else:
                rig.s=host.stance()
                rig.tick(230,host.HIGH)
                host.assert_caps(lib,rig.out,event)
                assert lib.read_tolerant()==0
            rig.check_host()
            print("PASS",sign,event,round(peak,4))
if __name__=="__main__":
    with tempfile.TemporaryDirectory(dir=host.ROOT/"99-临时文件") as td:
        work=Path(td)
        ctx=host.Context(work,host.build_full(work),None,None,None,None)
        try: run(ctx)
        finally: ctx.unload()

