#!/usr/bin/env python3

# saves the flight log from the Pico to a csv file, no more copy paste
# sends "log" over USB serial, keeps what comes between the START and END lines
# close the serial terminal first, only one program can have the port open
#
# python3 save_log.py
# python3 save_log.py --name hover_test    (adds a note to the file name)
# python3 save_log.py --summary            (also prints a short summary)
# python3 save_log.py --port /dev/ttyACM1

import argparse
import csv
import io
import os
import sys
import time

import serial


LOG_START = "=== FLIGHT LOG START"
LOG_END = "=== FLIGHT LOG END ==="
DISARM_FIRST = "Disarm first"

# USB serial on the Pico, the baud number doesn't matter
DEFAULT_PORT = "/dev/ttyACM0"
BAUD = 115200

# how long to wait for the START line, then for the next line once it's printing
WAIT_FOR_START_S = 5.0
WAIT_FOR_LINE_S = 3.0

LOGS_FOLDER = os.path.join(os.path.dirname(os.path.abspath(__file__)), "logs")


def read_log(port):
    port.reset_input_buffer()
    port.write(b"log\n")
    time.sleep(1)  # give the Pico a chance to start printing
    port.write(b"log\n") # send it twice, the first one can be lost if the Pico is still booting

    expected_lines = None
    header = None
    rows = []
    started = False
    last_line_time = time.time()
    send_time = time.time()

    while True:
        raw_line = port.readline()
        now = time.time()

        if not raw_line:
            if not started and now - send_time > WAIT_FOR_START_S:
                print("No log came back, is the Pico plugged in and running?")
                return None, None, None
            if started and now - last_line_time > WAIT_FOR_LINE_S:
                print("Log stopped in the middle, saving what came in")
                return header, rows, expected_lines
            continue

        last_line_time = now
        line = raw_line.decode("utf-8", errors="replace").strip()

        if not started:
            if line.startswith(DISARM_FIRST):
                print("Pico says: disarm first")
                return None, None, None
            if line.startswith(LOG_START):
                started = True
                # "=== FLIGHT LOG START (1234 lines) ==="
                try:
                    expected_lines = int(line.split("(")[1].split()[0])
                except (IndexError, ValueError):
                    expected_lines = None
            continue

        if line.startswith(LOG_END):
            return header, rows, expected_lines

        if header is None:
            if line.startswith("time_s,"):
                header = line
            continue

        # other prints from the Pico can land in the middle, keep only full csv lines
        if line.count(",") == header.count(","):
            rows.append(line)


def save_log(header, rows, name):
    os.makedirs(LOGS_FOLDER, exist_ok=True)
    file_name = time.strftime("flight_%Y-%m-%d_%H-%M-%S")
    if name:
        file_name += "_" + name.replace(" ", "_")
    file_path = os.path.join(LOGS_FOLDER, file_name + ".csv")

    with open(file_path, "w") as log_file:
        log_file.write(header + "\n")
        for row in rows:
            log_file.write(row + "\n")
    return file_path


def number(value):
    try:
        return float(value)
    except ValueError:
        return 0.0


def print_summary(header, rows):
    table = list(csv.DictReader(io.StringIO(header + "\n" + "\n".join(rows))))
    if not table:
        return

    times = [number(line["time_s"]) for line in table]
    # time jumps more than 1 s = disarmed and armed again
    arms = 1 + sum(1 for i in range(1, len(times)) if times[i] - times[i - 1] > 1.0)

    print()
    print("Summary")
    print("  lines:", len(table))
    print("  length: %.1f s" % times[-1])
    print("  arms:", arms)
    print("  throttle max: %.3f" % max(number(line["throttle"]) for line in table))
    print("  roll max: %.1f deg" % max(abs(number(line["roll"])) for line in table))
    print("  pitch max: %.1f deg" % max(abs(number(line["pitch"])) for line in table))

    if "height" in table[0]:
        heights = [number(line["height"]) for line in table if line.get("range_ok") == "1"]
        if heights:
            print("  height: %.2f to %.2f m" % (min(heights), max(heights)))

    if "position_x" in table[0]:
        position_x = [number(line["position_x"]) for line in table if line.get("flow_hold") == "1"]
        position_y = [number(line["position_y"]) for line in table if line.get("flow_hold") == "1"]
        if position_x:
            print("  position hold x: %.2f to %.2f m" % (min(position_x), max(position_x)))
            print("  position hold y: %.2f to %.2f m" % (min(position_y), max(position_y)))

    bad_reads = [number(line["bad_imu_reads"]) for line in table]
    print("  bad imu reads: %d" % max(bad_reads))

    land_reasons = sorted(set(line["land_reason"] for line in table if line.get("land_reason", "0") != "0"))
    if land_reasons:
        print("  land reason:", ", ".join(land_reasons))


def main():
    parser = argparse.ArgumentParser(description="Save the flight log from the Pico")
    parser.add_argument("--port", default=DEFAULT_PORT)
    parser.add_argument("--name", default="", help="note added to the file name")
    parser.add_argument("--summary", action="store_true", help="print a short summary")
    args = parser.parse_args()

    try:
        port = serial.Serial(args.port, BAUD, timeout=0.2)
    except serial.SerialException as error:
        print("Can't open", args.port, "-", error)
        print("Is the serial terminal still open?")
        sys.exit(1)

    with port:
        header, rows, expected_lines = read_log(port)

    if header is None or not rows:
        print("Nothing saved, the log is empty")
        sys.exit(1)

    file_path = save_log(header, rows, args.name)
    print("Saved", len(rows), "lines to", file_path)
    if expected_lines is not None and len(rows) != expected_lines:
        print("Pico said", expected_lines, "lines, got", len(rows))

    if args.summary:
        print_summary(header, rows)


if __name__ == "__main__":
    main()
