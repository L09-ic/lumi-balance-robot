#!/usr/bin/env python3
"""DM-MC02 laser rangefinder monitor (UART7 / USART10 forwarded to USART1).

The firmware on the board prints one of these lines per frame:
    U7>  299, 100
    U10>  1657, 100
(space + distance in mm + ", " + confidence + newline is the module's own
format; the U7>/U10> tag is added by the board firmware.)

Usage:
    python laser_monitor.py                      # COM18, run until Ctrl+C
    python laser_monitor.py -p COM5 -t 10        # 10 seconds
    python laser_monitor.py --csv laser.csv
"""

import argparse
import re
import sys
import time

import serial

FRAME = re.compile(rb"(U7|U10)>\s+(\d+),\s*(\d+)")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("-p", "--port", default="COM18")
    ap.add_argument("-b", "--baud", type=int, default=115200)
    ap.add_argument("-t", "--time", type=float, default=0.0,
                    help="seconds to run, 0 = forever")
    ap.add_argument("--csv", default=None, help="also log every frame to CSV")
    args = ap.parse_args()

    try:
        ser = serial.Serial(args.port, args.baud, timeout=0.05)
    except serial.SerialException as exc:
        print("Cannot open {}: {}".format(args.port, exc))
        return 1

    csv = open(args.csv, "w", encoding="utf-8") if args.csv else None
    if csv:
        csv.write("t_s,port,distance_mm,confidence\n")

    buf = b""
    start = time.time()
    stat = {b"U7": [None, None, 0], b"U10": [None, None, 0]}
    last_report = start

    print("listening on {} @ {} ... (Ctrl+C to stop)".format(args.port, args.baud))
    try:
        while True:
            buf += ser.read(4096)
            *lines, buf = buf.split(b"\n")
            for line in lines:
                m = FRAME.search(line)
                if not m:
                    continue
                port = m.group(1)
                dist = int(m.group(2))
                conf = int(m.group(3))
                stat[port][0] = dist
                stat[port][1] = conf
                stat[port][2] += 1
                if csv:
                    csv.write("{:.3f},{},{},{}\n".format(
                        time.time() - start, port.decode(), dist, conf))

            now = time.time()
            if now - last_report >= 1.0:
                el = now - start
                parts = []
                for key, name in ((b"U7", "UART7"), (b"U10", "USART10")):
                    d, c, n = stat[key]
                    fps = n / el if el > 0 else 0
                    if d is None:
                        parts.append("{:>7}: no data".format(name))
                    else:
                        parts.append("{:>7}: {:>5} mm  conf={:<3} ({:.0f} fps)".format(
                            name, d, c, fps))
                print("[{:6.1f}s] {}".format(el, " | ".join(parts)))
                last_report = now

            if args.time and (time.time() - start) >= args.time:
                break
    except KeyboardInterrupt:
        pass
    finally:
        ser.close()
        if csv:
            csv.close()

    print("\nfinal:")
    for key, name in ((b"U7", "UART7"), (b"U10", "USART10")):
        d, c, n = stat[key]
        if d is None:
            print("  {:>7}: no data (check wiring / 5V enable)".format(name))
        else:
            print("  {:>7}: {:>5} mm, confidence {}, {} frames".format(name, d, c, n))
    return 0


if __name__ == "__main__":
    sys.exit(main())
