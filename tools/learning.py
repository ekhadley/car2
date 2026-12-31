"""Does what live/wheel.py learns while steering help, and does it stay steady? python tools/learning.py DRIVE

Lets the controller follow the angles that the lane asked for in this drive, on the wheel model of bench.py, with wheels that are lighter and heavier than the one it starts from.
For each it prints how far off the wheel was in the first 30 seconds and in the last minute, how late, and how much it shook, without learning and with it.
Then it does the same with everything that it can learn at its limits, which is the worst that learning could end in.
The lane's angles are the recorded ones, so this doesn't show how the car moves in the lane.
"""
import json
import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np

import bench
import wheel
from logs import Drive

WHEELS = [(speed, spring, friction) for speed, springs in ((10.0, (0.01, 0.04)), (17.0, (0.02, 0.08)), (25.0, (0.06, 0.13, 0.2)), (30.0, (0.1, 0.22))) for spring in springs for friction in (0.12, 0.17, 0.28)]
LIMITS = {"spring": [wheel.MOST["spring"]] * len(wheel.LEARN_SPEEDS), "friction": wheel.MOST["friction"], "pull": wheel.MOST["pull"]}


def judge(wanted, angles):
    late = min(range(0, 75), key=lambda k: np.abs(wanted[:len(wanted) - 75] - angles[k:len(angles) - 75 + k]).mean())
    shaking = (angles - np.convolve(angles, np.ones(25) / 25, "same"))[25:-25].std()
    return np.abs(angles - wanted).mean(), late * bench.DT, shaking


def run(job):
    wanted, (speed, spring, friction), start, learns = job
    p, bias, shake = json.loads(bench.MODEL.read_text())["models"][0]
    p = np.array(p)
    p[1], p[4] = friction, spring
    if not learns:
        wheel.LEARN_SPRING = wheel.LEARN_FRICTION = 0.0
        wheel.PULL_TIME = 1e9
    wheel.START = start
    bench.seed(0)
    controller = wheel.Wheel(3.0)
    angles, _ = bench.drive(wanted, p, 0.25, speed, shake, start=wanted[0], controller=controller)
    first, last = round(30 / bench.DT), round(-60 / bench.DT)
    return [*judge(wanted[:first], angles[:first]), *judge(wanted[last:], angles[last:])], controller.learned.values()


if __name__ == "__main__":
    d = Drive(sys.argv[1])
    wanted = d["wanted"][(d["share"] == 1) & (d["speed"] > 23) & np.isfinite(d["wanted"])]
    plain = {"spring": [0.0] * len(wheel.LEARN_SPEEDS), "friction": 0.0, "pull": 0.0}
    print(f"{len(wanted) * bench.DT:.0f} s of wanted angles. Off in degrees, late in seconds, shaking in degrees")
    for name, start, learns in (("nothing known, no learning", plain, False), ("nothing known, learning", plain, True), ("from START, learning", wheel.START, True), ("everything at its limit, no learning", LIMITS, False)):
        with ProcessPoolExecutor(8) as pool:
            results = list(pool.map(run, [(wanted, w, start, learns) for w in WHEELS]))
        print(f"\n{name}\n  mph spring friction | first 30 s: off late shaking | last minute: off late shaking | learned at this speed: spring friction pull")
        for (speed, spring, friction), (n, v) in zip(WHEELS, results):
            print(f"  {speed * 2.237:3.0f} {spring:6.2f} {friction:8.2f} | {n[0]:15.2f} {n[1]:4.2f} {n[2]:7.2f} | {n[3]:16.2f} {n[4]:4.2f} {n[5]:7.2f} | {np.interp(speed, wheel.LEARN_SPEEDS, v['spring']):.3f} {v['friction']:.2f} {v['pull']:+.2f}")
