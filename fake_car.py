"""A pretend car and ESP for trying drive.py at the desk: python fake_car.py data/drive_2026-12-25_09-47-08.mkv data/can_2026-12-25_09-47-09.log --at 300

It starts drive.py on the recorded video, with two pretend serial ports. The camera's aim for the video has to be in data/DRIVE.aim.json (calibrate.py --write).
- The ESP is the real core.c from firmware/esp, with a made-up torque sensor.
- The car sends the messages of the recorded drive, except the wheel angle and the torques. Those come from a simple wheel that turns with the push (the model in wheel.py), and that starts straight.
The video can't react to the steering, so this shows whether the parts work together, and not how well the car would stay in the lane.
test_drive.py uses the same class to try failures.
"""
import argparse
import os
import random
import subprocess
import sys
import threading
import time
import tty
from pathlib import Path

import numpy as np

import wheel
from car import STRAIGHT

sys.path.insert(0, str(Path(__file__).parent / "firmware/esp"))
import esp_core

MODEL_FRICTION, MODEL_DAMPING = 0.55, 0.018   # the fit in wheel.py


def pretend_port():
    ours, theirs = os.openpty()
    tty.setraw(ours)
    tty.setraw(theirs)
    os.set_blocking(ours, False)
    return ours, os.ttyname(theirs), theirs


def read(port):
    try:
        return os.read(port, 4096)
    except BlockingIOError:
        return b""


def write(port, data):
    try:
        os.write(port, data)
    except BlockingIOError:   # nobody is reading
        pass


class FakeCar:
    def __init__(self, can_log=None, at=0.0):
        self.esp_port, self.esp_path, self._a = pretend_port()
        self.can_port, self.can_path, self._b = pretend_port()
        self.hands = 0.0            # Nm, positive is left
        self.angle = 0.0            # degrees, positive is left
        self.replace = {}           # message ID: data to send in place of the recorded one
        self.can_silent = False
        self.esp_dead = False       # neither answers nor drives the outputs
        self.sensor_broken = False
        self.garble = 0.0           # share of the ESP's answers that arrive damaged
        self.messages = self.load(can_log, at) if can_log else self.parked()
        self.restart_esp()
        self.running = True
        threading.Thread(target=self.run, daemon=True).start()

    @staticmethod
    def load(path, at):
        found, start = [], None
        for line in open(path):
            t, msg_id, data = line.split()
            start = start or float(t)
            if float(t) - start >= at:
                found.append((float(t) - start - at, msg_id, bytes.fromhex(data)))
        return found

    @staticmethod
    def parked():
        """Ten minutes in Park with the engine on."""
        every = {"025": (0.012, bytes(8)), "0B4": (0.024, bytes(8)), "260": (0.02, bytes(8)), "224": (0.024, bytes(8)), "394": (0.3, bytes(2)), "3BC": (1.0, bytes([0, 0x20, 0, 0, 0, 0, 0, 0])), "399": (1.0, bytes(7))}
        return sorted((k * period, msg_id, data) for msg_id, (period, data) in every.items() for k in range(int(600 / period)))

    def say(self, msg_id, data):
        """Send this now, and in place of every later message with this ID."""
        self.replace[msg_id] = data
        write(self.can_port, f"t{msg_id}{len(data)}{data.hex().upper()}\r".encode())

    def restart_esp(self, reset_reason=1):
        self.esp, self.esp_started, self.reset_reason, self.text = esp_core.Esp(self.now()), time.monotonic(), reset_reason, b""

    @staticmethod
    def now():
        return int(time.monotonic() * 1e6) & 0xFFFFFFFF

    def seen_torque(self):
        """What the steering computer believes, from the wires that the relays connect to it."""
        core = self.esp.core
        return 0.21 + 0.098 * ((core.black - 204) - (core.white - 206)) / 2 if core.relays and not self.esp_dead else self.hands

    def run(self):
        start = before = time.monotonic()
        speed, position = 0.0, 0
        while self.running:
            time.sleep(0.001)
            now = time.monotonic()
            self.time = now - start     # seconds into the messages
            # the wheel
            torque = self.seen_torque() - float(np.interp(speed, wheel.SPEEDS, wheel.HOLD)) * self.angle
            if abs(torque) > MODEL_FRICTION:
                self.angle += (torque - MODEL_FRICTION * np.sign(torque)) / MODEL_DAMPING * min(now - before, 0.005)
            before = now
            # the ESP
            if not self.esp_dead:
                difference = (self.hands - 0.11) / 0.00597
                red, green = (0, 1757) if self.sensor_broken else (round(1757 + difference / 2), round(1757 - difference / 2))
                *lines, self.text = (self.text + read(self.esp_port)).split(b"\n")
                commands = [c for c in map(esp_core.parse, lines) if c]
                for command in commands or [None]:
                    if command and command.kind in (4, 5):   # crash and hang: the watchdog restarts it
                        self.restart_esp(reset_reason=4 if command.kind == 4 else 7)
                        break
                    self.esp.step(self.now(), red, green, command)
                    if command:
                        answer = bytearray(self.esp.status(uptime_ms=int(1000 * (now - self.esp_started)), reset_reason=self.reset_reason))
                        if random.random() < self.garble:
                            answer[random.randrange(len(answer))] = 0x7E
                        write(self.esp_port, bytes(answer))
            # the bus
            asked = read(self.can_port)
            if b"V\r" in asked:
                write(self.can_port, b"b158aa7-dirty fake\r")
            while position < len(self.messages) and self.messages[position][0] <= self.time:
                _, msg_id, data = self.messages[position]
                position += 1
                data = self.replace.get(msg_id, data)
                if msg_id == "0B4":
                    speed = int.from_bytes(data[5:7], "big") * 0.01 / 3.6
                if msg_id == "025":
                    tenths = round((self.angle + STRAIGHT) * 10)
                    steps = round(tenths / 15)
                    data = ((steps & 0xFFF).to_bytes(2, "big") + data[2:4] + bytes([(tenths - 15 * steps & 0xF) << 4]) + data[5:])
                if msg_id == "260":
                    data = data[:1] + round(self.seen_torque() * 100).to_bytes(2, "big", signed=True) + data[3:]
                if not self.can_silent:
                    write(self.can_port, f"t{msg_id}{len(data)}{data.hex().upper()}\r".encode())


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("video")
    ap.add_argument("can_log")
    ap.add_argument("--at", type=float, default=0)
    ap.add_argument("--record", action="store_true", help="write drive.py's logs, for trying finish.py")
    args = ap.parse_args()
    fake = FakeCar(args.can_log, args.at)
    subprocess.run([sys.executable, "drive.py", *([] if args.record else ["--no-record"]), "--quiet", "--video", args.video, "--aim", str(Path(args.video).with_suffix(".aim.json")), "--at", str(args.at), "--esp", fake.esp_path, "--can", fake.can_path])
