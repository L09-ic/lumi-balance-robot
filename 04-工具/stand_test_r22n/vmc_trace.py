"""Offline analysis of one vmc_capture.py TSV. Use wheel_sim's Python environment."""
from pathlib import Path
import math
import sys
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"wheel_sim"/"contact"))
from control import kinematics


def pose(q10):
    # Same frame as plant.py, X forward. Joint feedback already has right-side signs applied.
    result = []
    for a,e in np.deg2rad(np.array(q10).reshape(2,2)/10+90):
        length, angle = kinematics(a,e)[:2]
        result.append([length*1000, -math.sin(angle)*length*1000,
                       math.cos(angle)*length*1000, math.degrees(angle)])
    return np.array(result)


def analyze(path):
    rows = []
    ref = summary = None
    with Path(path).open(encoding="ascii") as log:
        for line in log:
            t, name, state, *words = line.split()
            if name != "VMC":
                raise ValueError("not VMC_Bench")
            data = dict(word.split("=") for word in words)
            if state in ("DONE","FAULT") and rows and "off" in data:
                summary = state, data
                break
            if "q10" not in data:
                continue
            q = np.array(list(map(int,data["q10"].split(","))))
            if state == "READY" and not rows:
                ref = q
            if state == "RUN":
                rows.append((float(t),q,data["mNm"]))
    if not rows:
        print("No RUN position samples. Independent peaks cannot reconstruct a trajectory.")
        return
    if ref is None:
        print("No READY sample. Using first recorded RUN position as reference.")
        ref = rows[0][1]
    base = pose(ref)
    print("reference q10", ref)
    print("t_ms  dq_deg(LA LE RA RE)   L(pull,forward,up,db)   R(pull,forward,up,db)   cmd_mNm")
    for t,q,cmd in rows:
        shift = (pose(q)-base)*[-1,1,-1,1]
        print(f"{1000*(t-rows[0][0]):4.0f}", (q-ref)/10, np.round(shift,2).tolist(), cmd)
    print("Time from first recorded RUN position, host clock. Distances mm, angles degrees.")
    print("End", summary or "not captured")


if __name__ == "__main__":
    analyze(sys.argv[1])
