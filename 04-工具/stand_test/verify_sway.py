"""Compare sustained station keeping and later disturbances. No device I/O."""
import ctypes as ct
import os
from pathlib import Path
import tempfile

import numpy as np

import verify as v
import verify_chatter as model
import verify_recovery as steady

# index into verify_chatter.CASES, assumed chassis COM offset (mm)
PLANTS = [(4,-4), (7,-5), (1,0), (3,0)]
# Exercise both directions including deliberately difficult probes.
PULSES = (12,-12,20,-20,24,-24)


def push_trials(rev):
    outcomes = {}
    with tempfile.TemporaryDirectory() as folder:
        v.build(folder, fixed=True, revision=rev)
        lib = ct.CDLL(str(Path(folder)/"test.dll"))
        try:
            for i,com in PLANTS:
                for pulse in PULSES:
                    d,why = model.trial(lib, seconds=7, com=com/1000, push=pulse,
                                        push_ticks=(2000,2025), **model.CASES[i])
                    key = (i,com,pulse)
                    # Successful completion means HOLD for the entire trial.
                    # This alone is not proof of recovery to the start point.
                    held = len(d)==3500 and why=="STAND"
                    if not held:
                        print("Stopped",rev,key,why,len(d)/500)
                    outcomes[key] = held
        finally:
            if os.name=="nt":
                import _ctypes
                _ctypes.FreeLibrary(lib._handle)
    return outcomes


def main():
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument("--revision", type=int, choices=(29,30), default=29)
    new = parser.parse_args().revision
    old = new-1
    stats,holds = {},{}
    for rev in (old,new):
        arr = steady.run(rev)
        stats[rev] = arr.mean(axis=0)
        print("R",rev,"abs_path_mean path_pp slow_sd pitch_pp deltaTL hubL peak_path body_pp abs_body_mean")
        for k,row in enumerate(arr):
            print(k+1,*row.round(3))
        print("mean",*stats[rev].round(3),flush=True)
        holds[rev] = push_trials(rev)
        for amp in sorted(set(map(abs,PULSES))):
            results = [held for key,held in holds[rev].items() if abs(key[2])==amp]
            print("R",rev,amp,"N, 50 ms",sum(results),"/",len(results),flush=True)
    before,after = stats[old],stats[new]
    print("New stops",[k for k in holds[old] if holds[old][k] and not holds[new][k]])
    assert after[1]<before[1] and after[2]<before[2]
    assert after[4]<1.15*before[4] and after[5]<1.15*before[5]
    assert all(held for k,held in holds[new].items() if abs(k[2])==12)
    assert sum(holds[new].values())>=sum(holds[old].values())


if __name__=="__main__":
    main()
