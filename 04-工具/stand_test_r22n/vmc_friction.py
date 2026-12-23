"""Offline only. Sweep assumed hip friction in the suspended VMC test."""
import ctypes as ct
import math
import os
import shutil
import tempfile
from collections import deque
from pathlib import Path

import numpy as np
from verify_vmc import (ACK, FAULT, RUN, READY, F, HOME, HIP_NAMES, build, kinematics,
                        mj, suspended)


def stroke(lib, friction):
    p, d = suspended(HOME)
    for name in HIP_NAMES:
        dof = p.joint(name).dofadr[0]
        p.dof_frictionloss[dof] = friction
        p.dof_solref[dof, 0] = .002
        p.dof_solimp[dof, :2] = .999
    x = (F*8)(*HOME)
    out = (F*4)()
    for _ in range(200):
        state = lib.tick(x, out, 192, 0)
    assert state == READY and lib.tick(x, out, 1792, 0) == ACK
    def read():
        x[:4] = [d.joint(n).qpos[0]-math.pi/2 for n in HIP_NAMES]
        x[4:] = [d.joint(n).qvel[0] for n in HIP_NAMES]
        return np.array([kinematics(*(np.array(x[i:i+2])+math.pi/2))[0] for i in (0, 2)])
    initial = read()
    pull = np.zeros(2)
    effort = np.zeros(4)
    queue = deque([effort.copy() for _ in range(2)])
    peak = 0.
    for k in range(900):
        state = lib.tick(x, out, 1792, 0)
        if state == FAULT:
            assert lib.tick(x, out, 1792, 0) == FAULT and lib.off_status() == 15
            break
        assert state == RUN
        queue.append(np.array(out))
        effort += (queue.popleft()-effort)*(1-math.exp(-.002/.006))
        peak = max(peak, max(abs(np.array(out))))
        d.ctrl[[0,1,3,4]] = effort/p.actuator_gear[[0,1,3,4],0]
        for _ in range(4):
            mj.mj_step(p, d)
        pull = np.maximum(pull, initial-read())
    print(f"{friction:.3f}   {pull[0]*1000:.3f}   {pull[1]*1000:.3f}   {peak:.3f}   {lib.why()}"
          f"   {lib.half_ms(0)},{lib.half_ms(1)}   {lib.clipped_ticks(0)},{lib.clipped_ticks(1)}")
    assert peak<=.58
    return pull, lib.why()


def sweep(baseline):
    print("assumed_Nm L_mm R_mm max_cmd_Nm code halfMs clipTicks")
    with tempfile.TemporaryDirectory() as folder:
        tmp = Path(folder)
        build(tmp, baseline=baseline)
        for j, friction in enumerate((0, .05, .10, .12, .13, .14, .15, .16, .18, .20)):
            dst = tmp/f"case{j}.dll"
            shutil.copy(tmp/"vmc.dll", dst)
            lib = ct.CDLL(str(dst))
            try:
                pull, why = stroke(lib, friction)
                if friction == .15:
                    if baseline:
                        assert why == 9 and max(pull)<.0001
                    else:
                        assert why == 0 and .003<min(pull)<=max(pull)<.005
                if friction == .20:
                    assert why == 9 and max(pull)<.0001
            finally:
                if os.name == "nt":
                    import _ctypes
                    _ctypes.FreeLibrary(lib._handle)


if __name__ == "__main__":
    for baseline in (True,False):
        print("12 N baseline" if baseline else "13 N trial")
        sweep(baseline)
