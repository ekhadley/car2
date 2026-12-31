"""The CANable adapter with the patched firmware, as a serial port. Used by drive.py, canlog.py and the test tools. It needs only plain Python, so it runs on Gale as is."""
import glob
import os
import select
import termios
import time
import tty

FIRMWARE = b"b158aa7-dirty"


class Adapter:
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
        """Messages that arrived, as (ID in hex, data in hex). Empty if none came within `wait` seconds."""
        if not select.select([self.fd], [], [], wait)[0]:
            return []
        chunk = os.read(self.fd, 65536)
        assert chunk, "adapter unplugged"
        *lines, self.rest = (self.rest + chunk).split(b"\r")
        messages = []
        for line in lines:
            assert line[:1] in (b"t", b"T"), f"unexpected line from the adapter: {line}"
            id_end = 4 if line[:1] == b"t" else 9
            messages.append((line[1:id_end].decode(), line[id_end + 1:].decode()))
        return messages

    def send(self, msg_id, data):
        os.write(self.fd, f"t{msg_id}{len(data)}{data.hex().upper()}\r".encode())
