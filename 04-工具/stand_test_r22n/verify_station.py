"""Station keeping before and after a mid-run force pulse. Desktop only."""
import ctypes as ct
import os
from pathlib import Path
import tempfile

import numpy as np
import verify as v
import verify_chatter as model


def run(rev):
    rows=[]
    with tempfile.TemporaryDirectory() as folder:
        v.build(folder,fixed=True,revision=rev)
        lib=ct.CDLL(str(Path(folder)/"test.dll"))
        try:
            # Case number, assumed COM offset (mm), signed horizontal force (N).
            for i,com,force in [(1,-4,4),(3,0,-4),(4,-4,-4),(7,-5,4)]:
                d,why=model.trial(lib,seconds=78,com=com/1000,push=force,
                                  push_ticks=(19500,19550),**model.CASES[i])
                assert why=="STAND" and len(d)==39000,(rev,i,com,force,len(d),why)
                tail=d[-5000:]
                rows.append([np.ptp(d[14500:19500,2]),np.ptp(tail[:,2]),
                             np.ptp(tail[:,1]),abs(tail[:,2].mean()),
                             np.ptp(tail[:,4]),np.std(tail[:,3]),
                             np.max(abs(d[19500:24500,2]))])
                print(rev,i,com,force,*np.round(rows[-1],2),flush=True)
        finally:
            if os.name=="nt":
                import _ctypes
                _ctypes.FreeLibrary(lib._handle)
    return np.array(rows)


if __name__=="__main__":
    print("rev case com_mm N path_pp_before path_pp_end body_pp_end abs_path_mean pitch_pp speed_sd peak_after")
    for revision in (29,30):
        print("mean",revision,*run(revision).mean(axis=0).round(3),flush=True)
