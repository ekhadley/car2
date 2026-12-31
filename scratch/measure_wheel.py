"""Shake the wheel of the PARKED car with known pushes, to measure how it answers: python scratch/measure_wheel.py. drive.py has to be running, and it logs the answer.

THIS MOVES THE STEERING WHEEL, up to about 30 degrees each way and quickly. Hands off, about 50 seconds.
First 30 s of pushes of random size and length, which lean toward the center when the wheel is far out. Then 18 s of a push that swings back and forth, from slow to 4 times a second.
There is no controller in it, so that the log shows the wheel alone. It ends when the car leaves Park, reports a fault, or the wheel is past MOST degrees.
"""
import math
import random
import time

from parked_moves import ask, state

MOST = 42
STEP = 0.03
SIZES = (0.7, 1.0, 1.3, 1.6, 1.9, 2.2, 2.6)
random.seed(1)


def push(value):
    ask(push=round(value, 2))
    s = state()
    assert s["gear"] == "P" and s["speed"] == 0 and not s["warning"] and not s["error"] and abs(s["angle"]) < MOST and s["mode"] in ("pass", "push"), [s[k] for k in ("gear", "speed", "warning", "error", "angle", "mode", "why")]
    time.sleep(STEP)
    return s["angle"]


first = state()
assert first["gear"] == "P" and first["speed"] == 0 and abs(first["hands"]) < 0.7, first["hands"]
try:
    ask(mode="pass")
    time.sleep(0.5)
    ask(mode="push", push=0, hands="stop")   # "stop", or the wheel's own inertia would fade the push. Its share of the push needs a second to come up
    time.sleep(1.2)
    begin, angle, furthest = time.monotonic(), first["angle"], 0
    while time.monotonic() - begin < 30:
        size, length = random.choice(SIZES), random.uniform(0.12, 0.6)
        outward = random.random() < 0.5 - max(-0.5, min(0.5, abs(angle) / 14))
        value = size * (1 if (angle > 0) == outward else -1)
        end = time.monotonic() + length
        while time.monotonic() < end:
            angle = push(value)
            furthest = max(furthest, abs(angle))
            if abs(angle) > 14 and angle * value > 0:
                break
    print(f"random pushes done, furthest {furthest:.0f} degrees", flush=True)
    begin, furthest = time.monotonic(), 0
    while (t := time.monotonic() - begin) < 18:
        cycles = 0.4 * 18 / math.log(10) * (10 ** (t / 18) - 1)   # 0.4 to 4 per second
        angle = push(2.2 * math.sin(2 * math.pi * cycles) - 0.03 * angle)
        furthest = max(furthest, abs(angle))
    print(f"swinging push done, furthest {furthest:.0f} degrees", flush=True)
finally:
    ask(mode="pass", hands="fade")
