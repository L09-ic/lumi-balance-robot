"""A/B the parked-pose gate, then exercise the wheel interlock during alignment."""
import argparse,csv,math as m,tempfile
from pathlib import Path
from verify_full_r25 import host,init,model,plant_sample,RISING

def test(dll,sign,length,delta,mode):
    p=model()
    with tempfile.TemporaryDirectory(dir=dll.parent.parent) as td:
        ctx=host.Context(Path(td),dll,None,None,None,None)
        try:
            b=host.Rig(ctx.fresh_full())
            lib=b.lib
            lib.seed_imu.argtypes=[host.F]*2
            lib.inject_acc.argtypes=[host.F]*3
            def hold(l,offset):
                b.s=host.Sample(*plant_sample(init(p,sign,l,settle=0)))
                b.s[12]+=sign*m.radians(offset)
                lib.seed_imu(b.s[12],0.)
                lib.inject_acc(-m.sin(b.s[12]),0,m.cos(b.s[12]))
            hold(length,delta)
            b.tick(180,host.LOW)
            status=b.status()
            assert lib.enabled_hips()==0 and lib.enabled_hubs()==0
            state=b.one(host.HIGH)
            if state!=host.ENABLING:
                assert not any(b.out) and not lib.enabled_hips() and not lib.enabled_hubs()
                b.check_host()
                return status,0,'REJECT'
            assert mode!='far'
            peak=0.
            for tick in range(270):
                state=b.one(host.HIGH)
                assert state==RISING,b.status()
                peak=max(peak,abs(b.out[2]),abs(b.out[5]))
            assert peak<.01,peak
            if mode=='stuck':
                b.tick(80,host.HIGH)
                assert b.status()=='RISE_FOLD' and not any(b.out)
            elif mode=='abort':
                assert b.one(host.LOW)==host.TRIPPED and not any(b.out)
            else:
                hold(.166,0)
                assert b.tick(22,host.HIGH)==RISING and abs(b.out[2])>.04 and abs(b.out[5])>.04
                assert b.out[2]*sign>0 and b.out[5]*sign>0
                assert b.one(host.LOW)==host.TRIPPED and not any(b.out)
            b.tick(100,host.HIGH)
            assert lib.off_status()==63 and lib.read_hot()==0
            b.check_host()
            return status,1,mode
        finally:ctx.unload()

if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('--build',type=Path,required=True)
    ap.add_argument('--csv',type=Path,required=True)
    args=ap.parse_args()
    with tempfile.TemporaryDirectory() as td,args.csv.open('w',newline='') as f:
        w=csv.writer(f)
        w.writerow(['version','direction','length','delta','mode','low','enabled','result'])
        for version in ('R26','R27'):
            host.FULL_USER=(args.build/(version+'_User')).resolve()
            folder=Path(td)/version
            folder.mkdir()
            dll=host.build_full(folder)
            for s in [1,-1]:
                for l in [.106,.120,.135,.195,.200]:
                    for delta in [-5,5,-11]:
                        mode='far' if delta==-11 else 'align'
                        result=test(dll,s,l,delta,mode)
                        w.writerow([version,s,l,delta,mode,*result])
                        assert result[1]==int(version=='R27' and mode=='align'),(version,s,l,delta,result)
                if version=='R27':
                    for mode in ['stuck','abort']:
                        result=test(dll,s,.106,0,mode)
                        w.writerow([version,s,.106,0,mode,*result])
                        assert result[1]
    print('PASS parked geometry, queued push, stuck legs and switch abort')

