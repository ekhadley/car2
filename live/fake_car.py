"""A pretend car and ESP, for trying drive.py at the desk. drive.py starts this itself when it plays a recorded drive: python live/drive.py --test DRIVE

- The ESP is the real core.c from firmware/esp, with a made-up torque sensor.
- The car sends the messages of the recorded drive, except the wheel angle and the torques. Those come from a simple wheel that turns with the push (the model in wheel.py), and that starts straight. For a drive without recorded messages it goes a steady 60 mph.
The video can't react to the steering, so this shows whether the parts work together, and not how well the car would stay in the lane.
test_drive.py uses the same class to try failures.

    python live/fake_car.py data/DRIVE.mkv

It prints its two serial ports, then reads where to go in the drive from its input, a line like {"at": 440.0, "paused": false} each time. It ends when its input ends.
"""
import bisect
import json
import os
import random
import sys
import threading
import time
import tty
from pathlib import Path

import numpy as np

import recordings
import wheel
from car import STRAIGHT

sys.path.insert(0, str(Path(__file__).parent.parent / "firmware/esp"))
import esp_core

MODEL_FRICTION, MODEL_DAMPING = 0.55, 0.018   # the fit in wheel.py
OFTEN = ("025", "0B4", "224", "260")          # messages that the car sends every 12 to 24 ms
CRUISE = 26.8                                 # m/s, for a drive without the car's messages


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
    def __init__(self, can_log=None, at=0.0, speed=0.0):
        self.esp_port, self.esp_path, self._a = pretend_port()
        self.can_port, self.can_path, self._b = pretend_port()
        self.hands = 0.0            # Nm, positive is left
        self.angle = 0.0            # degrees, positive is left
        self.turning = 0.0          # degrees per second
        self.replace = {}           # message ID: data to send in place of the recorded one
        self.can_silent = False
        self.can_closed = False     # drive.py let go of the adapter
        self.can_open = False       # it sends the car's messages, as the real one does after O and until C
        self.esp_dead = False       # neither answers nor drives the outputs
        self.sensor_broken = False
        self.garble = 0.0           # share of the ESP's answers that arrive damaged
        self.messages = self.load(can_log) if can_log else self.steady(speed)
        self.play(at)
        self.restart_esp()
        self.running = True
        threading.Thread(target=self.run, daemon=True).start()

    @staticmethod
    def load(path):
        found = [line.split() for line in open(path)]
        start = float(found[0][0])
        return [(float(t) - start, msg_id, bytes.fromhex(data)) for t, msg_id, data in found]

    @staticmethod
    def steady(speed):
        """One of each message that drive.py needs: parked with the engine on, or driving at this speed in m/s. After the last message, the car keeps repeating them."""
        wheels = bytes(5) + round(speed * 360).to_bytes(2, "big") + bytes(1)
        return [(0.0, "025", bytes(8)), (0.0, "0B4", wheels), (0.0, "260", bytes(8)), (0.0, "224", bytes(8)), (0.0, "394", bytes(2)), (0.0, "3BC", bytes([0, 0 if speed else 0x20, 0, 0, 0, 0, 0, 0])), (0.0, "399", bytes(7))]

    def play(self, at, paused=False):
        """Go to this second of the messages. Paused, the car keeps repeating what it last said."""
        self.wish = (at, paused)

    def say(self, msg_id, data):
        """Send this now, and in place of every later message with this ID."""
        self.replace[msg_id] = data
        write(self.can_port, f"t{msg_id}{len(data)}{data.hex().upper()}\r".encode())

    def unplug_esp(self):
        self.esp_dead, self.can_closed = True, False   # opening the adapter closes it first
        time.sleep(0.05)            # the loop is done with the port
        os.close(self._a)
        os.close(self.esp_port)

    def restart_esp(self, reset_reason=1):
        self.esp, self.esp_started, self.reset_reason, self.text = esp_core.Esp(self.now()), time.monotonic(), reset_reason, b""
        self.collected = 0          # milliseconds of sensor readings sent since it started

    @staticmethod
    def now():
        return int(time.monotonic() * 1e6) & 0xFFFFFFFF

    def seen_torque(self):
        """What the steering computer believes, from the wires that the relays connect to it."""
        core = self.esp.core
        return 0.21 + 0.098 * ((core.black - 204) - (core.white - 206)) / 2 if core.relays and not self.esp_dead else self.hands

    def run(self):
        before = time.monotonic()
        speed, wish, latest, repeated = 0.0, None, {}, {True: 0.0, False: 0.0}

        def send(msg_id, data):
            nonlocal speed
            data = self.replace.get(msg_id, data)
            if msg_id == "0B4":
                speed = int.from_bytes(data[5:7], "big") * 0.01 / 3.6
            if msg_id == "025":
                tenths = round((self.angle + STRAIGHT) * 10)
                steps = round(tenths / 15)
                rate = round(self.turning) & 0xFFF
                data = ((steps & 0xFFF).to_bytes(2, "big") + data[2:4] + bytes([(tenths - 15 * steps & 0xF) << 4 | rate >> 8, rate & 0xFF]) + data[6:])
            if msg_id == "260":
                data = data[:1] + round(self.seen_torque() * 100).to_bytes(2, "big", signed=True) + data[3:]
            if self.can_open and not self.can_silent:
                write(self.can_port, f"t{msg_id}{len(data)}{data.hex().upper()}\r".encode())

        while self.running:
            time.sleep(0.001)
            now = time.monotonic()
            # the wheel
            torque = self.seen_torque() - float(np.interp(speed, wheel.SPEEDS, wheel.HOLD)) * self.angle
            self.turning = (torque - MODEL_FRICTION * float(np.sign(torque))) / MODEL_DAMPING if abs(torque) > MODEL_FRICTION else 0.0
            self.angle += self.turning * min(now - before, 0.005)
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
                while self.collected < int(1000 * (now - self.esp_started)):
                    self.collected += 1
                    if line := self.esp.collect(self.collected):
                        write(self.esp_port, line)
            # the bus
            asked = read(self.can_port)
            for command in asked.split(b"\r"):
                self.can_open = command == b"O" or self.can_open and command != b"C"
            self.can_closed |= asked.startswith(b"C\r") or b"\rC\r" in asked
            if b"V\r" in asked:
                write(self.can_port, b"b158aa7-dirty fake\r")
            if self.wish != wish:
                wish = at, paused = self.wish
                start, position = now - at, bisect.bisect(self.messages, at, key=lambda m: m[0])
                before_that = min(bisect.bisect(self.messages, at - 11, key=lambda m: m[0]), max(0, position - 100))   # the blinker's message comes every 10 seconds
                latest |= {msg_id: data for _, msg_id, data in self.messages[before_that:position]}
                repeated = {True: 0.0, False: 0.0}
                for msg_id, data in latest.items():
                    send(msg_id, data)
            while not paused and position < len(self.messages) and self.messages[position][0] <= now - start:
                _, msg_id, data = self.messages[position]
                position += 1
                latest[msg_id] = data
                send(msg_id, data)
            if paused or position == len(self.messages):
                for often, period in ((True, 0.02), (False, 0.25)):
                    if now - repeated[often] > period:
                        repeated[often] = now
                        for msg_id, data in latest.items():
                            if (msg_id in OFTEN) == often:
                                send(msg_id, data)


if __name__ == "__main__":
    video = Path(sys.argv[1])
    log = recordings.car_log(video)
    late = float(open(log).readline().split()[0]) - recordings.started(video) if log else 0   # how much later than the video the messages start, in seconds
    fake = FakeCar(log, speed=CRUISE)
    print(json.dumps({"esp": fake.esp_path, "can": fake.can_path}), flush=True)
    for line in sys.stdin:
        wish = json.loads(line)
        fake.play(max(0, wish["at"] - late), wish["paused"])
