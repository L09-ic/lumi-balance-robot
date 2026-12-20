"""Host only. Feed identical IMU and wheel data to R33 and R35."""
import ctypes as ct
from math import sin, cos
import os
from pathlib import Path
import tempfile

import verify as v


def compare(libs):
    _, d = v.start()
    s = v.sample(d)
    for lib in libs:
        lib.read_torque.restype = v.F
        lib.next_motion.restype = ct.c_char_p

    def tick(ch):
        results = []
        for lib in libs:
            out = v.Vec()
            state = lib.run_tick(v.Sample(*s), out, ch, 0, 45)
            results.append((state, bytes(out), tuple(lib.read_torque(i) for i in range(6))))
        assert results[0] == results[1], results
        return results[0][0]

    for _ in range(450):
        tick(192)
    assert tick(1792) == v.ENABLING
    for k in range(15000):
        t = k*v.DT
        s[12], s[15], s[16] = .043*sin(6*t), .258*cos(6*t), .06*sin(7*t)
        for i, side in ((2, -1), (5, 1)):
            s[i+6] = .75*sin(6*t) + side*.2*sin(9*t) + .09*cos(80*t)
            s[i] += v.DT*s[i+6]
        assert tick(1792) == v.HOLD, k
        if k % 500 == 0:
            assert all(not lib.next_motion() for lib in libs)
    assert tick(192) == v.TRIPPED
    assert tick(192) == v.MONITOR
    for tag, count in ((b"R", 250), (b"T", 150)):
        for _ in range(count):
            x, y = [lib.next_motion() for lib in libs]
            assert x.startswith(tag+b"33,") and y.startswith(tag+b"35,")
            assert x[3:] == y[3:]
    assert not libs[0].next_motion()
    for ms in range(20000, 30000, 2):
        assert libs[1].next_motion().startswith(f"Q35,{ms},".encode())
    assert not libs[1].next_motion()
    print("PASS R33/R35: 15000 ticks, all six commands, states, 250 snapshots, 150 summaries and 5000 trace rows")


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as root:
        libs = []
        try:
            for rev in (33, 35):
                folder = Path(root)/str(rev)
                folder.mkdir()
                v.build(str(folder), fixed=True, revision=rev)
                libs.append(ct.CDLL(str(folder/"test.dll")))
            compare(libs)
        finally:
            if os.name == "nt":
                import _ctypes
                for lib in libs:
                    _ctypes.FreeLibrary(lib._handle)
