"""The CANable adapter with the patched firmware, as a serial port. Used by drive.py, canlog.py and the test tools. It needs only plain Python, so it runs on Gale as is."""
import glob
import os
import re
import select
import termios
import time
import tty

FIRMWARE = b"b158aa7-dirty"
MESSAGE = re.compile(rb"(?:t([0-9A-F]{3})|T([0-9A-F]{8}))([0-8])((?:[0-9A-F]{2})*)")   # ID, how many bytes, the bytes


def parse(line):
    """(ID in hex, data in hex), or None when the line was damaged on the way."""
    found = MESSAGE.fullmatch(line)
    if not found or len(found[4]) != 2 * int(found[3]):
        return None
    return (found[1] or found[2]).decode(), found[4].decode()


class Adapter:
    garbled = 0   # damaged lines so far

    def __init__(self, path=None):
        ports = [path] if path else glob.glob("/dev/serial/by-id/*CANable2*")
        assert ports, "adapter not found: check the USB cable"
        self.fd = os.open(ports[0], os.O_RDWR | os.O_NOCTTY)
        tty.setraw(self.fd)
        self.close()
        version = self.ask(b"V")
        assert version.startswith(FIRMWARE), f"not the patched firmware, whose listen-only mode works: {version}"

    def command(self, text):
        os.write(self.fd, text + b"\r")
        time.sleep(0.05)

    def ask(self, text):
        """Only while closed, when no messages are coming in."""
        termios.tcflush(self.fd, termios.TCIFLUSH)
        self.command(text)
        return os.read(self.fd, 4096) if select.select([self.fd], [], [], 1)[0] else b""

    def open(self, listen_only):
        """The mode must be set before O, and it is forgotten when the adapter is unplugged."""
        self.rest = b""
        self.command(b"S6")  # 500 kbit/s
        self.command(b"M1" if listen_only else b"M0")
        termios.tcflush(self.fd, termios.TCIFLUSH)
        self.command(b"O")

    def close(self):
        self.command(b"C")

    def read(self, wait):
        """Messages that arrived, as (ID in hex, data in hex). Empty if none came within `wait` seconds. Damaged ones are left out and counted. When too many are, drive.py notices that messages are missing."""
        if not select.select([self.fd], [], [], wait)[0]:
            return []
        chunk = os.read(self.fd, 65536)
        assert chunk, "adapter unplugged"
        *lines, self.rest = (self.rest + chunk).split(b"\r")
        found = [parse(line) for line in lines]
        for line, message in zip(lines, found):
            if message is None:
                self.garbled += 1
                print(time.strftime("%H:%M:%S"), "damaged line from the CAN adapter:", line[:60], flush=True)
        return [message for message in found if message]

    def send(self, msg_id, data):
        os.write(self.fd, f"t{msg_id}{len(data)}{data.hex().upper()}\r".encode())
