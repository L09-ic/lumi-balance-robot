"""Replay R41's log through just the R42 paired-pause and sync attenuation code.
Logged trajectories stay fixed. This does not predict actual wheel motion.
"""
import csv
import ctypes as ct
import os
import tempfile
from pathlib import Path

import verify as v


def replay(lib, path):
    with path.open(encoding="utf-8-sig") as stream:
        rows = list(csv.DictReader(stream))
    left_request = 0.0
    output = []
    for i, row in enumerate(rows):
        def nm(field):
            return int(row[field + "_mNm"]) / 1000

        # R41 samples before MIT rounding. Undo sync to recover its two input
        # commands. Request direction uses the same low pass on the left base.
        assert i == 0 or int(row["ms"]) - int(rows[i - 1]["ms"]) == 2
        assert int(row["ramp_permille"]) == 1000
        left_base = nm("lqr") + nm("comp") - nm("yaw")
        left_request += .18 * (max(-.6, min(.6, left_base)) - left_request)
        sync = nm("sync")
        left, right = nm("left"), nm("right")
        io = (v.F * 10)(i == 0, int(row["near_permille"]) / 1000,
                         int(row["left_mrad_s"]) / 1000, int(row["right_mrad_s"]) / 1000,
                         nm("transfer_request"), left_request, sync, left + sync, right - sync)
        lib.replay_launch(io)
        change = io[9]
        adjusted = sync + change
        assert abs(change) <= .020001 and abs(change) <= abs(sync) / 2 + 1e-6
        assert sync * adjusted >= 0 and abs(adjusted) <= abs(sync) + 1e-7
        assert abs(left - change) <= .701 and abs(right + change) <= .561
        output.append((int(row["ms"]), sync*1000, adjusted*1000, change*1000,
                       (left-change)*1000, (right+change)*1000))
    print(path.name, len(rows), "ticks, changed", sum(bool(w[3]) for w in output))
    return output


if __name__ == "__main__":
    base = Path(__file__).resolve().parents[2] / "docs" / "实机记录"
    with tempfile.TemporaryDirectory() as folder:
        v.build(folder, fixed=True, revision=42)
        lib = ct.CDLL(str(Path(folder) / "test.dll"))
        try:
            event = replay(lib, base / "R41-84616ms.event.csv")
            tail = replay(lib, base / "R41-84616ms.torque.csv")
            window = [r for r in event if 45938 <= r[0] < 46004]
            assert len(window) == 33 and sum(r[3] for r in window) < 0
            assert not any(r[3] for r in tail)
            print("45.938 to 46.004 s mean R41 / R42 sync (mNm):",
                  *(round(sum(r[i] for r in window) / len(window), 3) for i in (1, 2)))
            changed = [r for r in event if r[3]]
            print("change extent (ms)", changed[0][0], changed[-1][0])
            with (base / "R42-起转回放.csv").open("w", encoding="utf-8", newline="") as out:
                writer = csv.writer(out, lineterminator="\n")
                writer.writerow(["ms", "R41_sync_mNm", "replayed_sync_mNm", "change_mNm",
                                 "replayed_left_mNm", "replayed_right_mNm"])
                writer.writerows([row[0], *(round(x, 4) for x in row[1:])] for row in event)
        finally:
            if os.name == "nt":
                import _ctypes
                _ctypes.FreeLibrary(lib._handle)
