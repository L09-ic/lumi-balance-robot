"""Listen to the R10/R11/R12/R27/R28/R29/R30 post-stop dump or convert an existing UART log."""
import argparse
import csv
from contextlib import ExitStack
from datetime import datetime
from pathlib import Path

FIELDS = ("ms pitch_mrad wy_mrad_s theta_mrad rate_mrad_s path_mm speed_mm_s "
          "left_mrad_s right_mrad_s left_mNm right_mNm comp_mNm trim_mm ax_mg bias_y_mrad_s left_mrad right_mrad left_fb_mNm right_fb_mNm").split()


R27_EXTRA = ("step_l_mNm step_r_mNm flips_l flips_r span_l_mrad_s span_r_mrad_s").split()
COLUMNS = FIELDS + R27_EXTRA
WIDTH = {b"R10":14, b"R11":len(FIELDS), b"R12":len(FIELDS), b"R27":len(COLUMNS), b"R28":len(COLUMNS), b"R29":len(COLUMNS),
         b"R30":len(COLUMNS)}
TREND = "ms path_mm min_mm max_mm peak_speed_mm_s pitch_mrad theta_mrad yaw_mrad trim_mm".split()


def capture(lines, dest):
    count = run = 0
    last = None
    slow_writer = None
    slow_last = None
    slow_run = 0
    with ExitStack() as stack, dest.with_suffix(".log").open("xb") as raw, dest.with_suffix(".csv").open(
        "x", encoding="utf-8", newline=""
    ) as table:
        writer = csv.writer(table)
        writer.writerow(["dump"] + COLUMNS)
        for line in lines:
            if not line:
                continue
            raw.write(line)
            raw.flush()
            tag = line.partition(b",")[0]
            if tag == b"T30":
                try:
                    rec = [int(n) for n in line.strip().split(b",")[1:]]
                except ValueError:
                    continue
                if len(rec) != len(TREND):
                    continue
                if slow_writer is None:
                    slow_file = stack.enter_context(dest.with_suffix(".trend.csv").open(
                        "x", encoding="utf-8", newline=""))
                    slow_writer = csv.writer(slow_file)
                    slow_writer.writerow(["dump"] + TREND)
                if slow_last is None or rec[0] <= slow_last:
                    slow_run += 1
                elif abs(rec[0]-slow_last-200) > 2:
                    print("Check trend gap", slow_last, "->", rec[0], flush=True)
                slow_last = rec[0]
                slow_writer.writerow([slow_run]+rec)
                slow_file.flush()
                continue
            if tag not in WIDTH:
                continue
            try:
                row = [int(n) for n in line.strip().split(b",")[1:]]
            except ValueError:
                continue
            if len(row) != WIDTH[tag]:
                continue
            if last is None or row[0] <= last:
                run += 1
                print("Dump", run, "starts at", row[0], "ms", flush=True)
            elif abs(row[0]-last-40) > 2:
                print("Check gap", last, "->", row[0], flush=True)
            last = row[0]
            writer.writerow([run]+row+[""]*(len(COLUMNS)-len(row)))
            table.flush()
            count += 1
    return count


def main():
    opts = argparse.ArgumentParser()
    source = opts.add_mutually_exclusive_group(required=True)
    source.add_argument("--port")
    source.add_argument("--log", type=Path)
    args = opts.parse_args()
    folder = Path(__file__).resolve().parents[2]/"99-临时文件"
    folder.mkdir(exist_ok=True)
    dest = folder/datetime.now().strftime("fixed_%Y%m%d_%H%M%S_%f")
    print("Saving .log and .csv under", dest, flush=True)
    if args.log:
        with args.log.open("rb") as lines:
            print(capture(lines,dest), "samples")
    else:
        import serial
        with serial.Serial(port=None,baudrate=115200,timeout=.5) as uart:
            uart.dtr = uart.rts = False
            uart.port = args.port
            uart.open()
            try:
                capture(iter(uart.readline,None),dest)
            except KeyboardInterrupt:
                pass


if __name__ == "__main__":
    main()
