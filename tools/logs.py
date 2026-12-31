"""Reads what drive.py and recorder.py wrote about a drive, for the other tools and for quick questions:

    from logs import Drive
    d = Drive("drive_2026-12-31_10-55-18")
    d["angle"], d["speed"]           one value per decision, 50 per second. Units and signs as in drive.py, NaN where there was none
    d.t                              their unix times
    d.car("024")                     times and data bytes of every message with this ID
    d.yaw()                          times and turning speed of the car, degrees per second, positive is left
    d.sensor()                       times, red and green in mV, 1,000 per second. None for drives before the ESP sent them
    d.health                         the recorder's lines during the drive
    d.tests()                        the pushes and held angles in it
"""
import csv
import json
import sys
import time
from dataclasses import dataclass
from pathlib import Path

import numpy as np

PROJECT = Path(__file__).parent.parent
DATA = PROJECT / "data"
sys.path.insert(0, str(PROJECT / "live"))
from car import Car
from esp_link import parse_line

MPH = 2.23694
WORDS = ("mode", "state", "esp", "brake", "blinker", "gear")   # columns that are not numbers


def drives():
    """The names of all drives that drive.py recorded, oldest first."""
    return sorted(p.name.removesuffix(".control.csv") for p in DATA.glob("drive_*.control.csv"))


def clock(t):
    return time.strftime("%H:%M:%S", time.localtime(t))


@dataclass
class Test:
    """One time that a push or a held angle was tried."""
    kind: str        # push or angle
    rows: slice      # of the drive
    steps: list      # (first row, wanted value) of each part, in Nm or degrees
    hands_off: int   # the row at which the driver touched the wheel, or the end


class Drive:
    def __init__(self, name):
        self.name = name.removesuffix(".control.csv")
        with open(DATA / f"{self.name}.control.csv") as file:
            rows = [row for row in csv.DictReader(file) if None not in row.values()]   # the last line may be cut off
        assert rows, f"{self.name} has no decisions in it"
        self.columns = {key: np.array([row[key] for row in rows]) if key in WORDS else np.array([float(row[key] or "nan") for row in rows]) for key in rows[0]}
        self.t = self["time"]
        self.messages = None
        self.health = []
        for path in sorted(DATA.glob("health_*.jsonl")):
            self.health += [e for e in map(json.loads, open(path)) if self.t[0] - 30 <= e["t"] <= self.t[-1] + 30]

    def __getitem__(self, column):
        return self.columns[column]

    def car(self, msg_id):
        if self.messages is None:
            self.messages = {}
            path = DATA / f"{self.name.replace('drive_', 'can_')}.log"
            for line in open(path):
                words = line.split()
                if len(words) == 3 and len(words[2]) % 2 == 0:
                    self.messages.setdefault(words[1], []).append((float(words[0]), words[2]))
        found = self.messages.get(msg_id, [])
        return np.array([t for t, _ in found]), [bytes.fromhex(data) for _, data in found]

    def yaw(self):
        """The sensor's zero is taken from where the car stood still."""
        t, data = self.car("024")
        rate = np.array([(((d[0] & 3) << 8 | d[1]) - 512) * 0.244 for d in data])
        still = np.interp(t, self.t, np.nan_to_num(self["speed"], nan=1)) == 0
        return t, rate - (rate[still].mean() if still.sum() > 100 else 0)

    def sensor(self):
        path = DATA / f"{self.name}.sensor.txt"
        if not path.exists():
            return None
        arrived, start, red, green = [], [], [], []
        for line in open(path):
            t, _, text = line.rstrip("\n").partition(" ")
            block = parse_line(text.encode())
            if block is None:
                continue   # the last line may be cut off
            if start and block.start < start[-1]:
                start = [s - start[-1] + block.start - 100 for s in start]   # the ESP restarted, and its clock too. Only the differences matter below
            arrived.append(float(t)); start.append(block.start); red.append(block.red); green.append(block.green)
        # Each line arrives some milliseconds late, never early. So the ESP's clock is matched to the least late lines around each one
        late = np.array(arrived) - np.array(start) / 1000
        width = 250   # lines on each side, 5 seconds
        least = np.array([late[max(0, i - width):i + width].min() for i in range(0, len(late), 50)])
        first = np.array(start) / 1000 + np.interp(np.arange(len(late)), np.arange(0, len(late), 50), least) - 0.02
        t = first[:, None] + np.arange(20) / 1000
        return t.ravel(), np.array(red).ravel(), np.array(green).ravel()

    def tests(self):
        found, mode, active = [], self["mode"], np.isin(self["mode"], ("push", "angle"))
        edges = np.flatnonzero(np.diff(np.r_[False, active, False].astype(int)))
        for a, b in zip(edges[::2], edges[1::2]):
            kind = str(mode[a])
            touched = np.flatnonzero(self["share"][a + 60:b] < 0.5)   # after the second in which its share comes up. Less than that can be the wheel's own weight
            goal = self["target"][a:b] if kind == "angle" else self["asked"][a:b]
            steps, i = [], 50
            while i < len(goal) - 8:   # a wanted value is one that stays for 0.16 s
                if np.ptp(goal[i:i + 8]) < 0.02 and (not steps or abs(goal[i] - steps[-1][1]) > 0.3):
                    steps.append((a + i, round(float(goal[i]), 1)))
                i += 1
            if steps:
                found.append(Test(kind, slice(a, b), steps, a + 60 + int(touched[0]) if len(touched) else b))
        return found


def message(msg_id, data):
    """A Car that has seen only this message, to decode it with: message("025", data).angle"""
    car = Car()
    car.update(msg_id, data)
    return car
