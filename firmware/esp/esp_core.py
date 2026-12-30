"""core.c, compiled for this computer, so that tests and fake_car.py run the ESP's real decisions."""
import binascii
import ctypes
import subprocess
import tempfile
from pathlib import Path

FOLDER = Path(__file__).parent
OFF, SWITCHING, PASS, FAULT = range(4)


class Command(ctypes.Structure):
    _fields_ = [("number", ctypes.c_int), ("kind", ctypes.c_int), ("push", ctypes.c_float)]


class Core(ctypes.Structure):
    _fields_ = [("mode", ctypes.c_int), ("push", ctypes.c_float), ("wanted", ctypes.c_float), ("hands", ctypes.c_float), ("red", ctypes.c_int), ("green", ctypes.c_int), ("black", ctypes.c_int), ("white", ctypes.c_int), ("relays", ctypes.c_bool), ("number", ctypes.c_int), ("last_push", ctypes.c_uint32), ("last_good", ctypes.c_uint32), ("switched", ctypes.c_uint32), ("last_step", ctypes.c_uint32), ("sensor_ok", ctypes.c_bool)]


with tempfile.TemporaryDirectory() as folder:   # its own copy, since several tests run at once
    subprocess.run(["gcc", "-shared", "-fPIC", "-O1", "-Wall", "-Wextra", "-Werror", "-o", f"{folder}/core.so", FOLDER / "src/core.c", "-lm"], check=True)
    library = ctypes.CDLL(f"{folder}/core.so")


def signed_line(text):
    return f"{text}*{binascii.crc_hqx(text.encode(), 0xFFFF):04x}\n".encode()


def parse(line):
    """The command in a line without its newline, or None if it is garbled."""
    command = Command()
    return command if library.parse_command(line, ctypes.byref(command)) else None


class Esp:
    """The ESP's control loop, with the time in microseconds given from outside."""

    def __init__(self, now=0):
        self.core = Core()
        library.core_start(ctypes.byref(self.core), ctypes.c_uint32(now))

    def step(self, now, red, green, command=None):
        library.core_step(ctypes.byref(self.core), ctypes.c_uint32(now & 0xFFFFFFFF), red, green, ctypes.byref(command) if command else None)
        return self.core

    def status(self, slowest=1000, uptime_ms=0, reset_reason=1):
        text = ctypes.create_string_buffer(160)
        library.format_status(text, 160, ctypes.byref(self.core), slowest, ctypes.c_uint32(uptime_ms), reset_reason)
        return text.value
