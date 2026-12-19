"""One VMC_Bench trial via the debug adapter. Receive only, no CH6 or motor control."""
import argparse
from datetime import datetime
from pathlib import Path
import re
import time

import serial
from serial.tools.list_ports import comports

FIELD = re.compile(r"[A-Za-z0-9]+=(?:-?[0-9]+(?:,-?[0-9]+)*|[0-9A-F]{2})")
ROOT = Path(__file__).resolve().parents[2]


def decode(raw):
    try:
        words = raw.decode("ascii").strip().split()
    except UnicodeDecodeError:
        return None
    if not raw.endswith(b"\n") or len(words) < 5 or words[0] != "VMC":
        return None
    if not all(FIELD.fullmatch(v) for v in words[2:]):
        return None
    fields = dict(v.split("=") for v in words[2:])
    if "code" not in fields or len(fields) != len(words)-2:
        return None
    if "ch6" in fields:
        sizes = dict(ch6=1, q10=4, L10=2, goal10=2, peak10=2, mNm=4)
    else:
        sizes = dict(off=1, peak10=2, dq100=4, cmdPk=4, fbPk=4, halfMs=2, clipTicks=2, cap10=1)
    if any(k not in fields or len(fields[k].split(",")) != n for k,n in sizes.items()):
        return None
    return words[1], fields


def capture(port, seconds, directory):
    if not any(p.device == port and (p.vid, p.pid) == (0xfaed, 0x4870) for p in comports()):
        raise RuntimeError("Expected Horco debug serial adapter on "+port)
    link = serial.Serial(None, 115200, timeout=.2)
    link.dtr = link.rts = False
    link.port = port
    directory.mkdir(parents=True, exist_ok=True)
    path = directory / datetime.now().strftime("vmc_%Y%m%d_%H%M%S.tsv")
    with link, path.open("x", encoding="ascii") as log:
        link.reset_input_buffer()
        t0 = time.monotonic()
        print("Listening", port, path, flush=True)
        last = None
        end = None
        seen_run = False
        n = rejected = 0
        while time.monotonic()-t0 < seconds:
            raw = link.read_until(b"\n", size=320)
            t = time.monotonic()-t0
            if end is not None and t >= end:
                break
            frame = decode(raw)
            if not frame:
                rejected += int(bool(raw))
                continue
            state, fields = frame
            if state != last:
                print(f"{t:.3f}", raw.decode("ascii").strip(), flush=True)
                last = state
            if state == "RUN":
                seen_run = True
                n += int("q10" in fields)
            if state == "FAULT" or (state == "DONE" and seen_run):
                if end is None:
                    end = t+1
            log.write(f"{t:.4f}\t"+raw.decode("ascii").strip()+"\n")
            log.flush()
        print("RUN position rows", n, "rejected fragments", rejected, "last", last)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", default="COM18")
    parser.add_argument("--seconds", type=float, default=90.)
    parser.add_argument("--dir", type=Path, default=ROOT/"99-临时文件")
    args = parser.parse_args()
    capture(args.port, args.seconds, args.dir)
