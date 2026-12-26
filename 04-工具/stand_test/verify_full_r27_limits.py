"""Verify R27 compression-only torque bounds and CAN recovery at 500 Hz."""
import tempfile
from pathlib import Path
import verify_full_state as host

def check(dll,mode):
    with tempfile.TemporaryDirectory(dir=dll.parent.parent) as tmp:
        ctx=host.Context(Path(tmp),dll,None,None,None,None)
        try:
            rig,lib=host._enter_hold(ctx)
            lib.inject_acc.argtypes=[host.F]*3
            lib.inject_acc(0,0,1)
            lib.rc_set(2,1558)
            for _ in range(2200):
                rig.s[8]=rig.s[11]=lib.read_cmd_speed()/.068
                rig.one(host.HIGH)
            def pose(mm,rate):
                rig.s=host.stance(mm)
                rig.s[6]=rig.s[9]=-rate
                rig.s[7]=rig.s[10]=rate
                rig.s[8]=rig.s[11]=lib.read_cmd_speed()/.068
            pose(174,3)
            lib.inject_acc(0,0,0)
            rig.one(host.HIGH)
            pose(180,0)
            rig.tick(124,host.HIGH)
            assert lib.read_drops()==2 and not lib.read_tolerant()
            if mode=='imu':
                rig.tick(70,host.HIGH)
                assert lib.read_shock_ticks()==195 and not lib.read_tolerant()
                rig.one(host.HIGH)
                assert lib.read_tolerant()==1
                host.assert_caps(lib,rig.out)
            else:
                lib.inject_acc(0,0,1)
                pose(145,-12)
                for i in range(41 if mode=='duty' else 1):
                    assert rig.one(host.HIGH)==host.HOLD
                    peak=max(abs(rig.out[j]) for j in (0,1,3,4))
                    if i<40:assert 5.2<peak<=9.,(i,peak)
                    else:assert peak<=5.2,peak
                if mode=='stale':
                    rig.one(host.HIGH,5)
                    host.assert_caps(lib,rig.out)
                if mode=='release':
                    pose(150,3)
                    rig.one(host.HIGH)
                    assert max(abs(rig.out[j]) for j in (0,1,3,4))<=5.2
            assert rig.one(host.LOW)==host.TRIPPED and not any(rig.out)
            rig.tick(100,host.LOW)
            assert lib.off_status()==63 and not lib.read_hot()
            rig.check_host()
            print('PASS',mode)
        finally:ctx.unload()

if __name__=='__main__':
    with tempfile.TemporaryDirectory(dir=host.ROOT/'99-临时文件') as tmp:
        dll=host.build_full(Path(tmp))
        for mode in ['duty','stale','release','imu']:
            check(dll,mode)

