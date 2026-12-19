"""Compare R27 and R28 on long contact runs. No target, probe or serial I/O."""
import ctypes as ct
import os
from pathlib import Path
import tempfile

import numpy as np
import verify as v
import verify_chatter as model

# Chatter case (zero-based), assumed fore-aft COM [mm], gyro error [rad/s].
# These are stress cases, not measurements of the real robot.
CASES = [(4,-12,0.), (4,-8,0.), (2,6,0.), (3,0,0.),
         (6,-5,.012), (0,0,0.), (9,0,0.), (7,-9,0.)]


def run(rev):
    rows = []
    with tempfile.TemporaryDirectory() as folder:
        v.build(folder, fixed=True, revision=rev)
        lib = ct.CDLL(str(Path(folder)/"test.dll"))
        try:
            for i,com,bias in CASES:
                d,why = model.trial(lib,seconds=26,com=com/1000,gyro_bias=bias,
                                    **model.CASES[i])
                assert why=="STAND" and len(d)==13000, (rev,i,com,len(d),why)
                tail = d[-4000:]
                path = tail[:,2]
                st = model.stats(d)
                rows.append([abs(path.mean()), np.ptp(path),
                             path.reshape(-1,250).mean(axis=1).std(),
                             np.ptp(tail[:,4]),st[2],st[4],np.max(abs(d[:,2])),
                             np.ptp(tail[:,1]),abs(tail[:,1].mean())])
        finally:
            if os.name=="nt":
                import _ctypes
                _ctypes.FreeLibrary(lib._handle)
    return np.array(rows)


def main():
    means = []
    for rev in (27,28):
        rows = run(rev)
        print("R",rev,"abs_path_mean path_pp slow_sd pitch_pp deltaTL hubL peak_path body_pp abs_body_mean")
        for k,row in enumerate(rows):
            print(k+1,*row.round(3))
        means.append(rows.mean(axis=0))
        print("mean",*means[-1].round(3),flush=True)
    base,new = means
    assert np.all(new[[0,1,2,7,8]]<base[[0,1,2,7,8]])
    assert new[4]<base[4]*1.15 and new[5]<base[5]*1.15


if __name__=="__main__":
    main()
