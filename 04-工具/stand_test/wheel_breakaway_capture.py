"""Capture Wheel_Breakaway serial output. Requires pyserial (system Python has it).

This script only listens. The test is started and stopped by the CH6 switch;
start this script first, then flip CH6 LOW -> HIGH. Only launch it after the
chassis is supported and BOTH wheels are off the ground.
"""
import argparse
import sys
import time
from datetime import datetime
from pathlib import Path

import serial


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", required=True)
    ap.add_argument("--seconds", type=float, default=90.0)
    args = ap.parse_args()

    folder = Path(__file__).resolve().parents[2] / "99-临时文件"
    folder.mkdir(exist_ok=True)
    dest = folder / datetime.now().strftime("wheel_breakaway_%Y%m%d_%H%M%S.log")
    out = bytearray()
    started = time.time()

    with serial.Serial(args.port, 115200, timeout=0.2) as uart:
        print("Listening on", args.port, "- flip CH6 LOW then HIGH after the prompt.", flush=True)
        while time.time() - started < args.seconds:
            line = uart.readline()
            if not line:
                continue
            out += line
            print(line.decode("utf-8", "replace").rstrip(), flush=True)
            if b"DONE:" in line or b"STOPPED:" in line:
                break
        else:
            print("[host] timeout; saved partial output", flush=True)
    dest.write_bytes(out)
    print("[host] saved", dest, flush=True)


if __name__ == "__main__":
    main()
