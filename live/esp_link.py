"""The USB line to the ESP32, whose program is in firmware/esp/. Every line in both directions ends in a checksum.

The ESP answers each command with a status. While commands come, it also sends every reading of the torque sensor: one per millisecond, 20 in a line.
"""
import binascii
import glob
from collections import namedtuple

import serial

VERSION = 3  # of the ESP's program, as in core.h
RESETS = {1: "power on", 3: "restarted by software", 4: "crash", 5: "watchdog", 6: "watchdog", 7: "watchdog", 9: "brownout"}  # esp_reset_reason()
# push and hands in Nm, positive is left. red and green in mV at the pins, black and white are output levels, slowest is the ESP's longest loop in microseconds
Status = namedtuple("Status", "number version mode push hands red green black white slowest uptime reset")
Readings = namedtuple("Readings", "start mode red green")   # start: milliseconds since the ESP started, of the first one. red and green: one value per millisecond
JUMP = 200  # mV from one millisecond to the next. In 2 hours of driving neither signal changed by more than 250 in 10 ms, and a knock on the box moved both by up to 800


def parse_line(line):
    """The Status or Readings in a line without its newline, or None if it is garbled."""
    text, star, checksum = line.rpartition(b"*")
    if not star or checksum != b"%04x" % binascii.crc_hqx(text, 0xFFFF):
        return None
    f = text.decode().split()
    if f[0] == "r":
        values = [int(f[3][i:i + 3], 16) for i in range(0, len(f[3]), 3)]
        return Readings(int(f[1]), f[2], values[::2], values[1::2])
    assert int(f[1]) == VERSION, f"the ESP runs version {f[1]} of its program, and this expects {VERSION}"
    return Status(int(f[0]), int(f[1]), f[2], int(f[3]) / 1000, int(f[4]) / 1000, *map(int, f[5:]))


class Esp:
    def __init__(self, path=None):
        ports = [path] if path else glob.glob("/dev/serial/by-id/*CP2102*")
        assert ports, "ESP not found: check the USB cable"
        self.port = serial.Serial(ports[0], 460800, timeout=0)  # opening it does not restart the ESP, as long as DTR and RTS stay equal
        self.rest = b""
        self.sent = self.answered = self.garbled = 0
        self.repeated = 0         # old answers that came again
        self.status = self.seen = None
        self.readings = []        # (the line, what it says) since the last take_readings()
        self.last = None          # the last Readings
        self.lost = 0             # milliseconds of readings that never arrived

    def send(self, kind, push=0.0):
        """kind: off, start (relays on), on (set the push, in Nm), ask, crash, hang."""
        self.sent += 1
        text = f"{self.sent} {kind} {round(push * 1000)}"
        self.port.write(f"{text}*{binascii.crc_hqx(text.encode(), 0xFFFF):04x}\n".encode())

    def read(self, now):
        """Take in the answers that have arrived. Returns the new ones."""
        *lines, self.rest = (self.rest + self.port.read(4096)).split(b"\n")
        new = []
        for line in lines:
            found = parse_line(line)
            if found is None:
                self.garbled += 1
                continue
            if isinstance(found, Readings):
                self.readings.append((line.decode(), found))
                continue
            if not (self.status.number if self.status else 0) < found.number <= self.sent:   # the USB line sent old data again at 7 of 12 starts on 2026-12-31. Taken as new, it would hide what the driver's hands do
                self.repeated += 1
                continue
            self.status = found
            self.seen = now
            self.answered += 1
            new.append(self.status)
        return new

    def take_readings(self):
        """The lines of sensor readings since the last call, and the largest jump of either signal from one millisecond to the next, in mV."""
        lines, largest = [], 0
        for line, block in self.readings:
            lines.append(line)
            missing = block.start - self.last.start - len(self.last.red) if self.last else 0   # below zero when the ESP restarted
            follows = self.last is not None and 0 <= missing <= 5   # its loop takes slightly over a millisecond
            if missing > 5:
                self.lost += missing
            for now, before in ((block.red, self.last and self.last.red), (block.green, self.last and self.last.green)):
                values = [before[-1], *now] if follows else now
                largest = max(largest, *(abs(b - a) for a, b in zip(values, values[1:])))
            self.last = block
        self.readings = []
        return lines, largest
