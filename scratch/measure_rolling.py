"""Measure how the wheel answers to small pushes while the car ROLLS SLOWLY on an empty lot or road: python scratch/measure_rolling.py push:1 push:1.5 angle:5

THIS MOVES THE STEERING WHEEL OF A MOVING CAR. drive.py has to be running, and it logs everything. This needs no network and no screen.
It switches pass-through on when the car stands still and the hands are off. Then it goes through the tests in order. Each one starts by itself, after two rising tones, when the car has gone steadily at 8 to 18 mph with a nearly straight wheel and light hands for 1.5 s.
- push:1 pushes with 1 Nm: 0.8 s left, 1.6 s right, 0.8 s left. That ends about where it began.
- angle:5 holds 5 degrees left, then right, then 0, for 2 s each.
Holding the wheel with more than 1.5 Nm or leaving 5 to 22 mph ends a test at once with a low tone, and it comes again later. The brake doesn't, so that the driver can hold the speed (Ethan). So does a wheel past 35 degrees, but that test is not repeated. Four rising tones: all done, and pass-through stays on. Three low tones: something failed, and it ended.
Start it there, because it would also begin on any slow street. Start drive.py with --quiet, so that only these tones play.
"""
import json
import math
import os
import struct
import subprocess
import sys
import time
import urllib.request
import wave

ADDRESS = os.environ.get("DRIVE", "http://localhost:7441")
MPH = 2.23694
MOST_ANGLE = 35
STRAIGHT = 0.8   # what drive.py's angle reads when the car goes straight, on 2026-12-31. Angles are around it
SOUNDS = {"start": (660, 990), "stopped": (330,), "done": (520, 660, 790, 1050)}


def state():
    return json.loads(urllib.request.urlopen(ADDRESS + "/state", timeout=2).read())


def ask(**what):
    urllib.request.urlopen(urllib.request.Request(ADDRESS + "/set", json.dumps(what).encode(), {"Content-Type": "application/json"}), timeout=2)


def play(name):
    path = f"/tmp/rolling_{name}.wav"
    with wave.open(path, "wb") as f:
        f.setnchannels(1); f.setsampwidth(2); f.setframerate(44100)
        f.writeframes(b"".join(struct.pack("<h", int(20000 * math.sin(2 * math.pi * tone * i / 44100))) for tone in SOUNDS[name] for i in range(7000)))
    if "DRIVE" not in os.environ:
        subprocess.Popen(["pw-play", path])


def say(text):
    print(time.strftime("%H:%M:%S"), text, flush=True)


def check(s):
    assert not s["error"], s["error"]
    assert not s["warning"], "the car reports a steering fault"


def in_the_way(s):
    mph = s["speed"] * MPH
    return "" if s["gear"] == "D" and 5 < mph < 22 and abs(s["hands"]) < 1.5 else f"gear {s['gear']}, {mph:.0f} mph, hands {s['hands']:.1f} Nm"


def wait_for_calm():
    since = None
    while True:
        s = state()
        check(s)
        calm = not in_the_way(s) and 8 < s["speed"] * MPH < 18 and abs(s["angle"]) < 8 and abs(s["hands"]) < 0.6 and s["mode"] == "pass"
        since = (since or time.monotonic()) if calm else None
        if since and time.monotonic() - since > 1.5:
            return s
        if s["mode"] == "off" and s["speed"] == 0 and s["gear"] == "P" and abs(s["hands"]) < 0.5:
            ask(mode="pass")
            time.sleep(0.5)
            say("pass-through on")
        time.sleep(0.05)


def run(kind, size):
    """True when it is done with, False to try again."""
    steps = [(size, 0.8), (-size, 1.6), (size, 0.8)] if kind == "push" else [(size, 2), (-size, 2), (0, 2)]
    ask(mode=kind, **{kind: STRAIGHT if kind == "angle" else 0})
    time.sleep(1.1)   # its share of the push needs a second to come up
    rows = []
    for value, seconds in steps:
        ask(**{kind: value + (STRAIGHT if kind == "angle" else 0)})
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            s = state()
            check(s)
            rows.append(s)
            if reason := in_the_way(s):
                ask(mode="pass")
                say(f"{kind} {size}: stopped, {reason}")
                play("stopped")
                return False
            if abs(s["angle"]) > MOST_ANGLE or s["mode"] != kind:
                ask(mode="pass")
                say(f"{kind} {size}: stopped at {s['angle']:.0f} degrees, {s['why']}. Not repeated")
                play("stopped")
                return True
            time.sleep(0.03)
    ask(mode="pass")
    say(f"{kind} {size}: done at {rows[0]['speed'] * MPH:.0f} mph, wheel from {min(r['angle'] for r in rows):+.1f} to {max(r['angle'] for r in rows):+.1f}, turning up to {max(abs(r['turning']) for r in rows):.0f} degrees/s")
    return True


tests = [(kind, float(size)) for kind, size in (word.split(":") for word in sys.argv[1:])]
assert tests and all(kind in ("push", "angle") and 0 < size <= {"push": 3, "angle": 14}[kind] for kind, size in tests), tests
try:
    for kind, size in tests:
        while True:
            wait_for_calm()
            play("start")
            time.sleep(0.7)
            if run(kind, size):
                break
        time.sleep(2)
    say("all done")
    play("done")
except BaseException:
    for _ in range(3):
        play("stopped")
        time.sleep(0.4)
    raise
finally:
    ask(mode="pass" if state()["mode"] != "off" else "off")
