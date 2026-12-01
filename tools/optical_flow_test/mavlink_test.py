#!/usr/bin/env python3

# MTF-01P on the PC in MAVLink mode, to see if the flow is finer than Micolink
# Micolink flow comes in steps of 0.2 rad/s (1 pixel a frame), MAVLink has float fields
#
# python3 mavlink_test.py                        live print of the MAVLink messages
# python3 mavlink_test.py --test slide           slow and quick 20 cm slide at 80 cm
# python3 mavlink_test.py --test slide --protocol micolink   same test in Micolink, to compare

import argparse
import struct
import sys
import time

import serial

import mtf01p_test


MAVLINK_ONE_START = 0xFE
MAVLINK_TWO_START = 0xFD
MAVLINK_SIGNED_FLAG = 0x01
SIGNATURE_LENGTH = 13

MESSAGE_HEARTBEAT = 0
MESSAGE_OPTICAL_FLOW = 100
MESSAGE_OPTICAL_FLOW_RAD = 106
MESSAGE_DISTANCE_SENSOR = 132

# message id -> name, extra byte for the checksum, full payload length, struct format
# from the MAVLink common.xml message list
MESSAGES = {
    MESSAGE_HEARTBEAT: ("HEARTBEAT", 50, 9, "<IBBBBB"),
    MESSAGE_OPTICAL_FLOW: ("OPTICAL_FLOW", 175, 34, "<QfffhhBBff"),
    MESSAGE_OPTICAL_FLOW_RAD: ("OPTICAL_FLOW_RAD", 138, 44, "<QIfffffIfhBB"),
    MESSAGE_DISTANCE_SENSOR: ("DISTANCE_SENSOR", 85, 39, "<IHHHBBBBff4fB"),
}

SLIDE_DISTANCE_CM = 20
STILL_SECONDS = 3.0
SLOW_SLIDE_SECONDS = 12.0 # 20 cm in about 10 s = 2 cm/s
QUICK_SLIDE_SECONDS = 5.0 # 20 cm in about 2 s


# X.25 checksum used by MAVLink
def add_to_checksum(checksum, value):
    value = value ^ (checksum & 0xFF)
    value = (value ^ (value << 4)) & 0xFF
    return ((checksum >> 8) ^ (value << 8) ^ (value << 3) ^ (value >> 4)) & 0xFFFF


class MavlinkReader:

    def __init__(self):
        self.buffer = bytearray()
        self.good_frames = 0
        self.bad_frames = 0
        self.message_counts = {}
        self.newest_distance_m = 0.0

    # one byte in, a reading out when a flow message is done
    def add_byte(self, rx_byte):
        self.buffer.append(rx_byte)
        result = None
        while True:
            # drop everything before a start byte
            while len(self.buffer) > 0 and self.buffer[0] not in (MAVLINK_ONE_START, MAVLINK_TWO_START):
                del self.buffer[0]
            if len(self.buffer) < 2:
                return result

            payload_length = self.buffer[1]
            if self.buffer[0] == MAVLINK_ONE_START:
                header_length = 6
                frame_length = header_length + payload_length + 2
            else:
                header_length = 10
                if len(self.buffer) < 3:
                    return result
                frame_length = header_length + payload_length + 2
                if self.buffer[2] & MAVLINK_SIGNED_FLAG:
                    frame_length += SIGNATURE_LENGTH
            if len(self.buffer) < frame_length:
                return result

            frame = bytes(self.buffer[:frame_length])
            message_id = frame[5] if frame[0] == MAVLINK_ONE_START else frame[7] | (frame[8] << 8) | (frame[9] << 16)
            if message_id not in MESSAGES:
                # can't check it without its extra byte, only count it when the next frame starts right after
                if len(self.buffer) == frame_length:
                    return result
                if self.buffer[frame_length] in (MAVLINK_ONE_START, MAVLINK_TWO_START):
                    self.message_counts[message_id] = self.message_counts.get(message_id, 0) + 1
                    del self.buffer[:frame_length]
                else:
                    del self.buffer[0]
                continue

            message = self.check_frame(frame, message_id, header_length, payload_length)
            if message is None:
                # not a real frame, try from the next byte
                del self.buffer[0]
                continue

            del self.buffer[:frame_length]
            reading = self.decode(message[0], message[1])
            if reading is not None:
                result = reading

    def check_frame(self, frame, message_id, header_length, payload_length):
        checksum = 0xFFFF
        for value in frame[1:header_length + payload_length]:
            checksum = add_to_checksum(checksum, value)
        checksum = add_to_checksum(checksum, MESSAGES[message_id][1])
        received = frame[header_length + payload_length] | (frame[header_length + payload_length + 1] << 8)
        if checksum != received:
            self.bad_frames += 1
            return None

        self.good_frames += 1
        self.message_counts[message_id] = self.message_counts.get(message_id, 0) + 1
        # MAVLink 2 cuts the zeros off the end, put them back
        full_length = MESSAGES[message_id][2]
        payload = frame[header_length:header_length + payload_length]
        payload = payload[:full_length] + bytes(max(0, full_length - len(payload)))
        return (message_id, payload)

    def decode(self, message_id, payload):
        if message_id == MESSAGE_DISTANCE_SENSOR:
            values = struct.unpack(MESSAGES[message_id][3], payload)
            self.newest_distance_m = values[3] * 0.01 # cm
            return None

        if message_id == MESSAGE_OPTICAL_FLOW_RAD:
            (time_us, integration_us, integrated_x, integrated_y, gyro_x, gyro_y, gyro_z,
             distance_time_us, distance_m, temperature, sensor_id, quality) = struct.unpack(MESSAGES[message_id][3], payload)
            if integration_us == 0:
                return None
            seconds = integration_us * 1e-6
            if distance_m > 0.0:
                self.newest_distance_m = distance_m
            reading = {}
            reading["message"] = "RAD"
            reading["flow_x"] = integrated_x / seconds # rad/s
            reading["flow_y"] = integrated_y / seconds
            reading["gyro_x"] = gyro_x / seconds
            reading["gyro_y"] = gyro_y / seconds
            reading["frame_ms"] = integration_us * 0.001
            reading["flow_quality"] = quality
            reading["distance_m"] = self.newest_distance_m
            return finish_reading(reading)

        if message_id == MESSAGE_OPTICAL_FLOW:
            (time_us, comp_x, comp_y, ground_distance, pixels_x, pixels_y, sensor_id, quality,
             rate_x, rate_y) = struct.unpack(MESSAGES[message_id][3], payload)
            if ground_distance > 0.0:
                self.newest_distance_m = ground_distance
            reading = {}
            reading["message"] = "FLOW"
            reading["flow_x"] = rate_x # rad/s, 0 if the sensor leaves it empty
            reading["flow_y"] = rate_y
            reading["pixels_x"] = pixels_x
            reading["pixels_y"] = pixels_y
            reading["speed_comp_x"] = comp_x # m/s, if the sensor fills it
            reading["speed_comp_y"] = comp_y
            reading["flow_quality"] = quality
            reading["distance_m"] = self.newest_distance_m
            return finish_reading(reading)

        return None


def finish_reading(reading):
    reading["pc_time"] = time.time()
    reading["speed_x"] = reading["flow_x"] * reading["distance_m"]
    reading["speed_y"] = reading["flow_y"] * reading["distance_m"]
    return reading


# Micolink reading in the same shape, flow is already rad/s (m/s at 1 m)
class MicolinkReader:

    def __init__(self):
        self.reader = mtf01p_test.Mtf01pReader()
        self.message_counts = {}

    def add_byte(self, rx_byte):
        reading = self.reader.add_byte(rx_byte)
        if reading is not None:
            reading["message"] = "MICOLINK"
            reading["pc_time"] = time.time()
        return reading


def message_names(reader):
    names = []
    for message_id, count in sorted(reader.message_counts.items()):
        if message_id in MESSAGES:
            names.append("%s x%d" % (MESSAGES[message_id][0], count))
        else:
            names.append("id %d x%d" % (message_id, count))
    return ", ".join(names)


def print_reading(reading):
    text = "%-4s flow x %+8.4f y %+8.4f rad/s | dist %5.3f m | speed x %+6.3f y %+6.3f m/s | quality %3u" % (
        reading["message"], reading["flow_x"], reading["flow_y"], reading["distance_m"],
        reading["speed_x"], reading["speed_y"], reading["flow_quality"])
    if reading["message"] == "RAD":
        text += " | gyro x %+6.3f y %+6.3f | frame %4.1f ms" % (reading["gyro_x"], reading["gyro_y"], reading["frame_ms"])
    if reading["message"] == "FLOW":
        text += " | pixels x %+4d y %+4d | comp x %+6.3f y %+6.3f" % (
            reading["pixels_x"], reading["pixels_y"], reading["speed_comp_x"], reading["speed_comp_y"])
    print(text)


#--------------------Slide test-------------------------//
def collect(port, reader, seconds):
    port.reset_input_buffer()
    readings = []
    received = bytearray()
    start = time.time()
    while time.time() - start < seconds:
        data = port.read(256)
        received += data
        for rx_byte in data:
            reading = reader.add_byte(rx_byte)
            if reading is not None:
                readings.append(reading)
    # what came in, so no frames can be told apart from no bytes
    if len(received) == 0:
        print("  no bytes at all, check wiring, port and baud")
    else:
        print("  %d bytes: %s" % (len(received), mtf01p_test.guess_protocol(bytes(received))))
    return readings


# smallest gap between two different flow values = the step size
def smallest_step(values):
    different = sorted(set(round(value, 6) for value in values))
    gaps = [higher - lower for lower, higher in zip(different, different[1:]) if higher - lower > 1e-6]
    if len(gaps) == 0:
        return 0.0
    return min(gaps)


def summary(name, readings):
    # sensor may send both flow messages, use the one it sends most
    kinds = [reading["message"] for reading in readings]
    if len(kinds) > 0:
        most = max(set(kinds), key=kinds.count)
        readings = [reading for reading in readings if reading["message"] == most]
    if len(readings) < 2:
        print("%-12s no flow frames! check the protocol setting and wiring" % name)
        return
    moved_x = 0.0
    moved_y = 0.0
    for previous, reading in zip(readings, readings[1:]):
        time_step = reading["pc_time"] - previous["pc_time"]
        if time_step <= 0.0 or time_step > 0.1:
            time_step = 0.01
        moved_x += reading["speed_x"] * time_step
        moved_y += reading["speed_y"] * time_step
    flow_values = [reading["flow_x"] for reading in readings] + [reading["flow_y"] for reading in readings]
    zero_frames = sum(1 for reading in readings if reading["flow_x"] == 0.0 and reading["flow_y"] == 0.0)
    distance = sum(reading["distance_m"] for reading in readings) / len(readings)
    if len(set(flow_values)) == 1 and readings[0]["message"] == "FLOW":
        print("%-12s OPTICAL_FLOW has no rad/s values, only pixels, send the live print instead" % name)
        return
    print("%-12s %s moved x %+6.1f cm y %+6.1f cm | step %.4f rad/s (%.1f cm/s at %.2f m) | %d values | zero %3.0f%% | %d frames"
          % (name, readings[0]["message"], moved_x * 100.0, moved_y * 100.0, smallest_step(flow_values), smallest_step(flow_values) * distance * 100.0,
             distance, len(set(flow_values)), 100.0 * zero_frames / len(readings), len(readings)))


def slide_test(port, reader):
    print("=== SLIDE TEST ===")
    print("Sensor pointing down, lens 80 cm above a textured floor, tape on the floor along forward.")
    input("Hold it still at 80 cm. Press Enter, keep still for %.0f s... " % STILL_SECONDS)
    still = collect(port, reader, STILL_SECONDS)
    input("Next: slide SLOWLY %d cm forward over about 10 s, then stop. Press Enter and start... " % SLIDE_DISTANCE_CM)
    slow = collect(port, reader, SLOW_SLIDE_SECONDS)
    input("Next: slide %d cm forward in about 2 s, then stop. Press Enter and start... " % SLIDE_DISTANCE_CM)
    quick = collect(port, reader, QUICK_SLIDE_SECONDS)

    print()
    print("Messages seen: %s" % message_names(reader))
    summary("still", still)
    summary("slow 20 cm", slow)
    summary("quick 20 cm", quick)
    print()
    print("Good = slow and quick both close to 20 cm on one axis, small step, few zero frames in the slow slide.")
    print("Send this summary back, once in Micolink and once in MAVLink.")


def main():
    parser = argparse.ArgumentParser(description="MTF-01P MAVLink test")
    parser.add_argument("--port", default="/dev/ttyUSB2")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--rate", type=float, default=10.0, help="prints per second")
    parser.add_argument("--protocol", choices=["mavlink", "micolink"], default="mavlink")
    parser.add_argument("--test", choices=["slide"], help="guided slide test with a short summary")
    arguments = parser.parse_args()

    try:
        port = serial.Serial(arguments.port, arguments.baud, timeout=0.1)
    except serial.SerialException as error:
        print("Can't open %s: %s" % (arguments.port, error))
        sys.exit(1)

    print("Listening on %s at %d baud for %s, Ctrl+C to stop" % (arguments.port, arguments.baud, arguments.protocol))
    if arguments.protocol == "mavlink":
        reader = MavlinkReader()
    else:
        reader = MicolinkReader()

    if arguments.test == "slide":
        try:
            slide_test(port, reader)
        except KeyboardInterrupt:
            print()
        port.close()
        return

    recent_bytes = bytearray()
    newest = None
    last_print = time.time()
    last_names = time.time()
    last_data = time.time()
    try:
        while True:
            data = port.read(256)
            if data:
                last_data = time.time()
                recent_bytes += data
            for rx_byte in data:
                reading = reader.add_byte(rx_byte)
                if reading is not None:
                    newest = reading

            now = time.time()
            if now - last_names >= 2.0:
                last_names = now
                print("--- messages so far: %s" % message_names(reader))
            if now - last_print >= 1.0 / arguments.rate:
                last_print = now
                if now - last_data > 1.0:
                    print("No bytes coming in, check wiring and baud")
                elif newest is None:
                    print("Bytes coming in but no flow messages (%s)" % mtf01p_test.guess_protocol(bytes(recent_bytes)))
                else:
                    print_reading(newest)
                recent_bytes = bytearray()
    except KeyboardInterrupt:
        print()
    finally:
        port.close()


if __name__ == "__main__":
    main()
