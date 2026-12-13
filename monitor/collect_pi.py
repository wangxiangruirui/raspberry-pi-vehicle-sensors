"""Run over SSH on the Pi. GPIO23 is the only driven line."""
import json
import os
import select
import signal
import struct
import time
import ctypes as ct
from pathlib import Path

import gpiod
from gpiod.line import Bias, Direction, Edge, Value
from smbus2 import SMBus, i2c_msg


def read_block(bus, address, register, count):
    request = i2c_msg.write(address, [register])
    reply = i2c_msg.read(address, count)
    bus.i2c_rdwr(request, reply)
    return bytes(reply)


def init_imu(bus):
    for address in (0x68, 0x69):
        try:
            if bus.read_byte_data(address, 0x75) != 0x68:
                continue
            # Wake up, use the X gyro clock, 21 Hz low-pass, ±250 °/s, ±2 g.
            bus.write_byte_data(address, 0x6B, 1)
            time.sleep(0.05)
            for reg, value in ((0x1A, 4), (0x1B, 0), (0x1C, 0)):
                bus.write_byte_data(address, reg, value)
            return address
        except OSError:
            continue
    return None


class Encoder:
    """The same native counter runs in the dashboard and the C experiment."""
    def __init__(self):
        lib = self.lib = ct.CDLL(str(Path.home() / "Documents/exp/encoder.so"), use_errno=True)
        lib.encoder_open.argtypes = [ct.c_int]
        lib.encoder_open.restype = ct.c_void_p
        lib.encoder_read.argtypes = [ct.c_void_p, ct.POINTER(ct.c_int64),
                                     ct.POINTER(ct.c_uint64), ct.POINTER(ct.c_uint64)]
        lib.encoder_close.argtypes = [ct.c_void_p]
        lib.encoder_close.restype = None
        with open("/dev/gpiochip0", "rb", buffering=0) as chip:
            self.handle = lib.encoder_open(chip.fileno())
        if not self.handle:
            raise OSError(ct.get_errno(), "encoder_open")
        self.position, self.total = ct.c_int64(), ct.c_uint64()
        self.stats = (ct.c_uint64 * 2)()

    def read(self):
        if self.lib.encoder_read(self.handle, ct.byref(self.position),
                                 ct.byref(self.total), self.stats) < 0:
            raise OSError(ct.get_errno(), "encoder_read")
        return self.position.value, self.total.value

    def close(self):
        self.lib.encoder_close(self.handle)
        self.handle = None


class Sonar:
    def __init__(self):
        self.lines = gpiod.request_lines(
            "/dev/gpiochip0", consumer="vehicle-sonar",
            config={
                23: gpiod.LineSettings(direction=Direction.OUTPUT, output_value=Value.INACTIVE),
                24: gpiod.LineSettings(edge_detection=Edge.BOTH, bias=Bias.PULL_DOWN),
            },
        )
        self.sent = self.rise = self.next_ping = 0
        self.distance = None

    def read(self):
        # Linux timestamps both echo edges even while the IMU is being read.
        if self.lines.wait_edge_events(timeout=0):
            for event in self.lines.read_edge_events(max_events=64):
                stamp = event.timestamp_ns
                if not self.sent or not 0 <= stamp - self.sent <= 30_000_000:
                    continue
                if event.event_type == gpiod.EdgeEvent.Type.RISING_EDGE:
                    self.rise = stamp
                elif self.rise and stamp > self.rise:
                    self.distance = round((stamp - self.rise) * 0.00001715, 1)
                    self.sent = self.rise = 0
        now = time.monotonic_ns()
        if self.sent and now - self.sent >= 30_000_000:
            self.distance = None
            self.sent = self.rise = 0
        if now >= self.next_ping:
            self.sent = now
            self.next_ping = now + 100_000_000
            self.lines.set_value(23, Value.ACTIVE)
            try:
                until = time.monotonic_ns() + 10_000
                while time.monotonic_ns() < until:
                    pass
            finally:
                self.lines.set_value(23, Value.INACTIVE)
        return self.distance


def collect(control=False):
    # Closing the SSH channel terminates this process and releases all line requests.
    signal.signal(signal.SIGPIPE, signal.SIG_DFL)
    bus = imu = encoder = analog = sonar = None
    enabled = False
    retry_at = analog_at = sonar_retry = 0
    deadline = time.monotonic()
    try:
        while True:
            now = time.monotonic()
            if control and select.select([0], [], [], 0)[0]:
                command = os.read(0, 256)
                if not command:
                    break
                enabled = command[-1:] == b"1"
                sonar_retry = 0
                if not enabled and sonar is not None:
                    sonar.lines.release()
                    sonar = None
            distance = None
            if enabled:
                try:
                    if sonar is None and now >= sonar_retry:
                        sonar = Sonar()
                    if sonar is not None:
                        distance = sonar.read()
                except OSError:
                    if sonar is not None:
                        sonar.lines.release()
                    sonar = None
                    sonar_retry = now + 2
            if now >= retry_at:
                retry_at = now + 2
                if bus is None:
                    try:
                        bus = SMBus(1)
                    except OSError:
                        pass
                if bus is not None and imu is None:
                    imu = init_imu(bus)
                if encoder is None:
                    try:
                        encoder = Encoder()
                    except OSError:
                        pass

            raw = counts = None
            sampled = time.monotonic()
            if imu is not None:
                try:
                    # One aligned burst includes a temperature word between acceleration and gyro.
                    block = read_block(bus, imu, 0x3B, 14)
                    raw = struct.unpack(">hhh2xhhh", block)
                except OSError:
                    imu = None
            if bus is not None and sampled >= analog_at:
                analog_at = sampled + 0.049
                try:
                    # PCF8591 returns the previous conversion as its first byte.
                    analog = [read_block(bus, 0x48, channel, 2)[1] for channel in (0, 1)]
                except OSError:
                    analog = None
            if encoder is not None:
                try:
                    counts = encoder.read()
                except OSError:
                    encoder.close()
                    encoder = None

            status = "off" if not enabled else "busy" if sonar is None else "on"
            stats = list(encoder.stats) if encoder is not None else None
            print(json.dumps([round(sampled, 6), raw, counts, analog, distance, status, stats]), flush=True)
            deadline += 0.02
            if deadline < sampled:
                deadline = sampled + 0.02
            time.sleep(max(0, deadline - time.monotonic()))
    finally:
        if sonar is not None:
            sonar.lines.release()
        if encoder is not None:
            encoder.close()
        if bus is not None:
            bus.close()


if __name__ == "__main__":
    collect(control=globals().get("CONTROL", False))
