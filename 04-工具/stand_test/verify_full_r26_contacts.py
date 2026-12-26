"""Replay synthetic IMU/hip measurements through both firmware state machines.
These fixtures test classifications, not the dynamics of free fall or recovery.
"""
import argparse
import csv
import tempfile
from pathlib import Path
from verify_full_r25 import host, init, model, plant_sample


def test(dll, sign, length, event):
    sample = host.Sample(*plant_sample(init(model(),sign,length,settle=0)))
    with tempfile.TemporaryDirectory(dir=dll.parent.parent) as td:
        ctx = host.Context(Path(td),dll,None,None,None,None)
        try:
            b = host.Rig(ctx.fresh_full())
            host.arm(b)
            b.s = sample
            if event == "near":
                b.s[12] -= sign*host.DEG
            elif event == "recover":
                b.s[15] = -sign*.50
            for ticks in range(1,61):
                state = b.one(host.HIGH)
                if state == host.TRIPPED:
                    assert b.status() == ("FALL_FRONT" if sign>0 else "FALL_REAR")
                    assert not any(b.out) and b.lib.read_expected_off()==63
                    assert b.tick(100,host.HIGH)==host.TRIPPED and b.lib.off_status()==63
                    b.check_host()
                    return 2*ticks
                assert state==host.HOLD,b.status()
                if ticks==15 and event=="brief":
                    b.s=host.stance(length*1000)
            b.check_host()
            return 0
        finally:
            ctx.unload()


def main():
    ap=argparse.ArgumentParser()
    ap.add_argument("--build",type=Path,required=True)
    ap.add_argument("--csv",type=Path,required=True)
    args=ap.parse_args()
    with tempfile.TemporaryDirectory() as td, args.csv.open("w",newline="") as out:
        writer=csv.writer(out)
        writer.writerow(["version","side","length_m","fixture","stop_ms_or_zero"])
        for version in ("R25","R26"):
            host.FULL_USER=(args.build/(version+"_User")).resolve()
            folder=Path(td)/version
            folder.mkdir()
            dll=host.build_full(folder)
            for event in ("brief","near","recover","sustained"):
                results=[test(dll,s,l,event) for s in (1,-1) for l in (.106,.15,.20)]
                print(version,event,results)
                for (s,l),duration in zip(((s,l) for s in (1,-1) for l in (.106,.15,.20)),results):
                    writer.writerow([version,s,l,event,duration])
                if version=="R26":
                    assert results==[80 if event=="sustained" else 0]*6


if __name__=="__main__":
    main()
