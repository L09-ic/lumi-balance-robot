"""Listen to the R10/R11/R12/R27/R28/R29/R30/R31/R32/R33/R34/R35/R36/R37/R38/R39/R40/R41/R42 post-stop dump or convert an existing UART log."""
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
         b"R30":len(COLUMNS), b"R31":len(COLUMNS), b"R32":len(COLUMNS), b"R33":len(COLUMNS), b"R34":len(COLUMNS), b"R35":len(COLUMNS), b"R36":len(COLUMNS), b"R37":len(COLUMNS), b"R38":len(COLUMNS), b"R39":len(COLUMNS), b"R40":len(COLUMNS), b"R41":len(COLUMNS), b"R42":len(COLUMNS)}
TREND = "ms path_mm min_mm max_mm peak_speed_mm_s pitch_mrad theta_mrad yaw_mrad trim_mm".split()
TREND31 = TREND + "left_mm right_mm half_diff_mNm sync_mNm left_only right_only".split()


TREND40 = TREND31 + ["raw_z_urad_s","corrected_z_urad_s","right_minus_left_mm"]
YAW40 = ("start_tick_ms calibrated cal_tick_ms stop_ms boot_urad_s used_urad_s "
         "hold_imu_fault hold_ms post_imu_fault post_ms").split()


TRACE35 = ("ms pitch_mrad wy_mrad_s path_mm speed_mm_s left_mrad_s right_mrad_s "
           "lqr_mNm yaw_mNm comp_mNm assist_l_mNm assist_r_mNm damping_l_mNm damping_r_mNm "
           "sync_mNm left_mNm right_mNm left_fb_mNm right_fb_mNm near_permille ramp_permille").split()


TRACE36 = TRACE35 + ["transfer_request_mNm", "transfer_mNm"]


TRACE37 = TRACE36 + ["pair_cut_l_mNm", "pair_cut_r_mNm"]
TRACE_SCHEMAS = {b"Q35":TRACE35, b"Q36":TRACE36, b"Q37":TRACE37, b"Q38":TRACE37, b"Q39":TRACE37, b"Q40":TRACE37, b"Q41":TRACE37, b"Q42":TRACE37}
EVENT41 = TRACE36 + ["left_rotor_raw", "right_rotor_raw"]
TRIGGER41 = ["start_tick_ms", "trigger_ms", "samples"]
START39 = TRACE37 + ["theta_mrad","trim_mm","yaw_mrad","early_speed_mm_s"]


def capture(lines, dest):
    count = run = 0
    last = None
    trace_writer = trace_last = None
    trace_run = 0
    start_writer = start_last = None
    start_run = 0
    trigger_writer = event_writer = event_last = None
    event_run = 0
    yaw_writer = None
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
            if tag in (b"D41", b"E41", b"D42", b"E42"):
                try:
                    data = [int(n) for n in line.strip().split(b",")[1:]]
                except ValueError:
                    continue
                if tag in (b"D41", b"D42"):
                    if len(data) != len(TRIGGER41):
                        continue
                    if trigger_writer is None:
                        descriptor = stack.enter_context(dest.with_suffix(".trigger.csv").open(
                            "x", encoding="utf-8", newline=""))
                        trigger_writer = csv.writer(descriptor)
                        trigger_writer.writerow(["dump"] + TRIGGER41)
                    event_run += 1
                    event_last = None
                    trigger_writer.writerow([event_run] + data)
                    descriptor.flush()
                elif len(data) == len(EVENT41):
                    if event_writer is None:
                        events = stack.enter_context(dest.with_suffix(".event.csv").open(
                            "x", encoding="utf-8", newline=""))
                        event_writer = csv.writer(events)
                        event_writer.writerow(["dump"] + EVENT41)
                    if event_last is not None and data[0]-event_last != 2:
                        print("Check event gap", event_last, "->", data[0], flush=True)
                    event_last = data[0]
                    event_writer.writerow([event_run] + data)
                    events.flush()
                continue
            if tag in (b"Y40", b"Y41", b"Y42"):
                try:
                    rec = [int(n) for n in line.strip().split(b",")[1:]]
                except ValueError:
                    continue
                if len(rec) != len(YAW40):
                    continue
                if yaw_writer is None:
                    yaw_file = stack.enter_context(dest.with_suffix(".yaw.csv").open(
                        "x", encoding="utf-8", newline=""))
                    yaw_writer = csv.writer(yaw_file)
                    yaw_writer.writerow(YAW40)
                yaw_writer.writerow(rec)
                yaw_file.flush()
                continue
            if tag in (b"S39", b"S40", b"S41", b"S42"):
                try:
                    rec = [int(n) for n in line.strip().split(b",")[1:]]
                except ValueError:
                    continue
                if len(rec) != len(START39):
                    continue
                if start_writer is None:
                    start_file = stack.enter_context(dest.with_suffix(".start.csv").open(
                        "x", encoding="utf-8", newline=""))
                    start_writer = csv.writer(start_file)
                    start_writer.writerow(["dump"] + START39)
                if start_last is None or rec[0] <= start_last:
                    start_run += 1
                elif rec[0]-start_last != 16:
                    print("Check startup gap", start_last, "->", rec[0], flush=True)
                start_last = rec[0]
                start_writer.writerow([start_run]+rec)
                start_file.flush()
                continue
            if tag in TRACE_SCHEMAS:
                schema = TRACE_SCHEMAS[tag]
                try:
                    rec = [int(n) for n in line.strip().split(b",")[1:]]
                except ValueError:
                    continue
                if len(rec) != len(schema):
                    continue
                if trace_writer is None:
                    trace_file = stack.enter_context(dest.with_suffix(".torque.csv").open(
                        "x", encoding="utf-8", newline=""))
                    trace_writer = csv.writer(trace_file)
                    trace_writer.writerow(["dump"] + TRACE37)
                if trace_last is None or rec[0] <= trace_last:
                    trace_run += 1
                elif rec[0]-trace_last != 2:
                    print("Check torque gap", trace_last, "->", rec[0], flush=True)
                trace_last = rec[0]
                trace_writer.writerow([trace_run]+rec+[""]*(len(TRACE37)-len(rec)))
                trace_file.flush()
                continue
            if tag in (b"T30", b"T31", b"T32", b"T33", b"T34", b"T35", b"T36", b"T37", b"T38", b"T39", b"T40", b"T41", b"T42"):
                columns = TREND if tag == b"T30" else (TREND40 if tag in (b"T40", b"T41", b"T42") else TREND31)
                try:
                    rec = [int(n) for n in line.strip().split(b",")[1:]]
                except ValueError:
                    continue
                if len(rec) != len(columns):
                    continue
                if slow_writer is None:
                    slow_file = stack.enter_context(dest.with_suffix(".trend.csv").open(
                        "x", encoding="utf-8", newline=""))
                    slow_writer = csv.writer(slow_file)
                    slow_writer.writerow(["dump"] + TREND40)
                if slow_last is None or rec[0] <= slow_last:
                    slow_run += 1
                elif abs(rec[0]-slow_last-200) > 2:
                    print("Check trend gap", slow_last, "->", rec[0], flush=True)
                slow_last = rec[0]
                slow_writer.writerow([slow_run]+rec+[""]*(len(TREND40)-len(rec)))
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
