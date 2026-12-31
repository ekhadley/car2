"""Fit a model of the rolling wheel to whole tests of measure_rolling.py, with the controller in the loop, and find settings with it.

    uv run --no-project --with scipy --with numpy --with numba python scratch/fit_loop.py

The model: the push (with the ESP's limit on its speed) plus what the steering wheel's own weight adds at the sensor -> the motor's help, late by a lag -> the wheel, with friction, damping, a force toward the center and a steady pull. The laptop sees the angle late.
RUNS lists the tests: file, when it started, seconds until the driver touched the wheel, and the settings of wheel.py at the time.
"""
import csv
import itertools
import time

import numpy as np
from numba import njit
from scipy.optimize import least_squares

OLD = (0.25, 0.035, 1.0, 1.2, 0.10, 0.06, 40, 0)
NEW = (0.12, 0.01, 0.6, 0.3, 0.03, 0.03, 40, 0)
RUNS = [("/tmp/drive_2026-12-31_10-23-55.control.csv", "10:43:47", 7.0, OLD), ("/tmp/roll2.csv", "10:49:39", 4.9, NEW), ("/tmp/roll2.csv", "10:49:48", 7.0, NEW), ("/tmp/roll2.csv", "10:49:59", 6.6, NEW), ("/tmp/roll2.csv", "10:50:09", 6.2, NEW)]
DT, SUB = 0.02, 8
PUSH = np.linspace(0, 6, 601)
PAST = np.maximum(PUSH - 0.32, 0)
HELP = 2.28 * (PAST - 0.42 * (1 - np.exp(-PAST / 0.42)))


@njit(cache=True)
def loop(want, start, share, p, g, slew):
    """want: the wanted angle at every step. p: the car. g: the settings. Returns the angle, the push and the target."""
    gain, friction, damping, spring, pull, tau, late, sw = p
    KP, KD, KI, KF, KH, LEAD, RATE, ACC = g
    n = len(want)
    angle, pushes, targets = np.empty(n), np.empty(n), np.empty(n)
    a, w, motor, acc, push, total, target, speed = start, 0.0, 0.0, 0.0, 0.0, 0.0, start, 0.0
    past_a, past_w = np.full(n + 10, start), np.zeros(n + 10)
    before = 0.0
    for i in range(n):
        past_a[i + 9], past_w[i + 9] = a, w
        k = late / DT
        j = int(k); f = k - j
        sa = round(past_a[i + 9 - j] * (1 - f) + past_a[i + 8 - j] * f, 1)
        sw_ = round(past_w[i + 9 - j] * (1 - f) + past_w[i + 8 - j] * f)
        mix = min(1.0, (i + 1) * DT)     # the push fades in over the first second
        gap = want[i] - target
        if ACC > 0:                      # a wanted angle that also speeds up and slows down gently
            top = min(RATE, np.sqrt(2 * ACC * abs(gap)))
            goal = np.sign(gap) * top
            speed += min(ACC * DT, max(-ACC * DT, goal - speed))
            if abs(gap) < 0.02 and abs(speed) < ACC * DT * 1.5:
                speed = gap / DT
            step = speed * DT
        else:
            step = min(RATE * DT, max(-RATE * DT, gap))
        target += step
        error = target - sa
        h = KP * (error + LEAD * (step / DT - sw_)) + KD * (step / DT - sw_) + KH * target + KF * min(1.0, max(-1.0, step / DT / 5)) + total
        asked = np.sign(h) * np.interp(abs(h), HELP * share, PUSH)
        if mix >= 1 and abs(error) > 0.3 and (abs(asked) < 3 or asked * error < 0):
            total = min(3.0, max(-3.0, total + KI * error * DT))
        asked = mix * min(3.0, max(-3.0, asked))
        goal = 0.0 if asked * push < 0 else asked
        for s in range(SUB):
            d = DT / SUB
            if s >= 2:   # the command and the ESP take a few ms
                push += min(slew * d, max(-slew * d, goal - push))
            seen = push - sw * acc
            motor += d / tau * (np.sign(seen) * np.interp(abs(seen), PUSH, HELP) * share - motor)
            free = w + d * gain * (motor - spring * a - pull - damping * w)
            new = np.sign(free) * max(abs(free) - d * gain * friction, 0.0)
            acc += 0.25 * ((new - w) / d - acc)
            w = new
            a += d * w
        angle[i], pushes[i], targets[i] = a, push, target
    return angle, pushes, targets


def steps(n, size=5.0):
    t = np.arange(n) * DT
    return np.where(t < 1.12, 0, np.where(t < 3.14, size, np.where(t < 5.14, -size, 0.0)))


def load(path, clock, until):
    rows = [r for r in csv.DictReader(open(path)) if None not in r.values() and r["seen"]]
    first = next(i for i, r in enumerate(rows) if r["mode"] == "angle" and time.strftime("%H:%M:%S", time.localtime(float(r["time"]))) == clock)
    rows = rows[first:first + int(until / DT)]
    return np.array([float(r["angle"]) for r in rows]), float(rows[0]["speed"])


real = [load(*r[:3]) for r in RUNS]
SHARE = [float(np.interp(v, [0, 3.1, 6.3, 9, 13], [1.0, 0.58, 0.40, 0.35, 0.35])) for _, v in real]


def car(q, i):
    return np.array([np.exp(q[0]), np.exp(q[1]), np.exp(q[2]), np.exp(q[3]), q[7 + i], np.exp(q[4]), min(0.1, np.exp(q[5])), np.exp(q[6])])


def predict(q, i):
    return loop(steps(len(real[i][0])), real[i][0][0], SHARE[i], car(q, i), np.array(RUNS[i][3], dtype=float), 15.0)[0]


def miss(q):
    return np.concatenate([(predict(q, i) - real[i][0])[50::2] for i in range(len(RUNS))])


if __name__ == "__main__":
    begin = time.time()
    fits = [least_squares(miss, [np.log(g), np.log(f), np.log(d), np.log(0.035), np.log(t), np.log(l), np.log(0.0005)] + [0.1] * 5, loss="soft_l1", diff_step=1e-2, max_nfev=80) for g, f, d, t, l in itertools.product((2500, 6000), (0.2, 0.4), (0.003, 0.01), (0.03, 0.06), (0.01, 0.03))]
    fits.sort(key=lambda f: f.cost)
    print("costs", [round(f.cost) for f in fits[:6]], f"{time.time() - begin:.0f} s")
    for f in fits[:2]:
        p = car(f.x, 0)
        print(f"gain {p[0]:.0f}, friction {p[1]:.2f}, damping {p[2]:.4f}, centering {p[3]:.3f}, motor lag {p[5] * 1000:.0f} ms, angle late {p[6] * 1000:.0f} ms, wheel's weight {p[7] * 1000:.2f}, pulls {np.round(f.x[7:], 2)}")
    peaks = lambda a: " ".join(f"{v:+5.1f}" for v in (a[60:155].max(), a[160:255].min() if len(a) > 200 else np.nan, a[260:320].max() if len(a) > 300 else np.nan))
    for i in range(len(RUNS)):
        a = predict(fits[0].x, i)
        print(f"run {i + 1}: real peaks {peaks(real[i][0])} | model {peaks(a)} | typical miss {np.median(np.abs(a - real[i][0])[50:]):.1f}")

    models = [f.x for f in fits[:3]]
    def judge(g, slew):
        total, worst = 0.0, 0.0
        for q in models:
            for i in (1, 2):
                for heavier in (1.0, 0.7, 1.4):
                    p = car(q, i); p[0] *= heavier
                    a, _, target = loop(steps(400), 0.0, 0.38, p, np.array(g, dtype=float), slew)
                    over = max(a[56:157].max() - 5, -5 - a[157:257].min(), 0)
                    t = np.arange(400) * DT
                    b, _, moving = loop(4 * np.sin(np.pi * np.maximum(t - 1.2, 0) / 2), 0.0, 0.38, p, np.array(g, dtype=float), slew)
                    total += np.abs(a - steps(400))[56:].mean() + 1.0 * np.abs(b - moving)[80:].mean() + 0.3 * over + 0.5 * np.ptp(a[215:255])
                    worst = max(worst, over)
        return total / 18, worst
    begin = time.time()
    print("now:", judge(NEW, 15.0))
    results = []
    rng = np.random.default_rng(0)
    for n in range(2500):
        g = (rng.uniform(0.03, 0.3), rng.uniform(0, 0.03), rng.uniform(0.1, 1.5), rng.uniform(0, 0.4), rng.uniform(0, 0.06), rng.uniform(0, 0.1), rng.choice([20, 30, 40]), rng.choice([0, 80, 150, 300]))
        slew = float(rng.choice([15.0, 40.0]))
        results.append((*judge(g, slew), slew, g))
    results.sort(key=lambda r: r[0])
    print(f"{time.time() - begin:.0f} s of searching. KP KD KI KF KH LEAD RATE ACC")
    for limit in (15.0, 40.0):
        for score, worst, slew, g in [r for r in results if r[2] == limit][:4]:
            print(f"score {score:.2f}, worst overshoot {worst:.1f}, push limit {slew:.0f}:", " ".join(f"{v:.3g}" for v in g))
