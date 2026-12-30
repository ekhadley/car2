"""The USB line to the ESP32, whose program is in firmware/esp/. Every line in both directions ends in a checksum."""
import binascii
import glob
from collections import namedtuple

import serial

VERSION = 1  # of the ESP's program, as in core.h
RESETS = {1: "power on", 3: "restarted by software", 4: "crash", 5: "watchdog", 6: "watchdog", 7: "watchdog", 9: "brownout"}  # esp_reset_reason()
# push and hands in Nm, positive is left. red and green in mV at the pins, black and white are output levels, slowest is the ESP's longest loop in microseconds
Status = namedtuple("Status", "number version mode push hands red green black white slowest uptime reset")


class Esp:
    def __init__(self, path=None):
        ports = [path] if path else glob.glob("/dev/serial/by-id/*CP2102*")
        assert ports, "ESP not found: check the USB cable"
        self.port = serial.Serial(ports[0], 115200, timeout=0)  # opening it does not restart the ESP, as long as DTR and RTS stay equal
        self.rest = b""
        self.sent = self.answered = self.garbled = 0
        self.status = self.seen = None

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
            text, star, checksum = line.rpartition(b"*")
            if not star or checksum != b"%04x" % binascii.crc_hqx(text, 0xFFFF):
                self.garbled += 1
                continue
            f = text.decode().split()
            assert int(f[1]) == VERSION, f"the ESP runs version {f[1]} of its program, and this expects {VERSION}"
            self.status = Status(int(f[0]), int(f[1]), f[2], int(f[3]) / 1000, int(f[4]) / 1000, *map(int, f[5:]))
            self.seen = now
            self.answered += 1
            new.append(self.status)
        return new
