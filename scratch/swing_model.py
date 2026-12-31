"""Why does the parked wheel swing when it holds an angle, and what stops it? python scratch/swing_model.py data/drive_DATE.control.csv

Fits a model of the parked wheel to a control log with parked pushes: the motor's help as a function of the torque that the computer sees, inertia, friction, and tires that twist and then slip.
Then it lets the real wheel.py and core.c steer that model, and the moving wheel from the drive of 2026-12-25 (the fit in wheel.py), with different settings.
"""
import csv
import sys
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares

ROOT = Path(__file__).parent.parent
sys.path[:0] = [str(ROOT / "live"), str(ROOT / "firmware/esp")]
import esp_core
import wheel

DT, SUB = 0.02, 10
rows = [r for r in csv.DictReader(open(sys.argv[1])) if None not in r.values() and r["seen"] and r["angle"]]
t, angle, seen, assist, hands = (np.array([float(r[k]) for r in rows]) for k in ("time", "angle", "seen", "assist", "hands"))
start = next(i for i, r in enumerate(rows) if r["mode"] in ("push", "angle"))

# the motor's help, median by seen torque
edges = np.arange(-3.25, 3.3, 0.25)
level = np.array([np.median(assist[(seen > a) & (seen <= b)]) if ((seen > a) & (seen <= b)).sum() > 20 else np.nan for a, b in zip(edges, edges[1:])])
mid = (edges[1:] + edges[:-1]) / 2
ok = ~np.isnan(level)
help_ = lambda s: np.interp(s, mid[ok], level[ok] / 1000)

rate = np.gradient(angle, t)
windows = np.array([i for i in range(start, len(rows) - 25, 5) if np.abs(np.diff(t[i:i + 21]) - DT).max() < 0.01 and np.ptp(angle[i:i + 21]) > 0.5 and np.abs(hands[i:i + 21]).max() < 0.8 and abs(angle[i]) < 45])


def tires(p, a):
    """The tires' torque for a whole history of angles: it grows with the angle and then slips."""
    stiff, most = p[1], p[2]
    z, out = 0.0, np.empty(len(a))
    for i in range(len(a)):
        step = a[i] - a[i - 1] if i else 0.0
        z = np.clip(z + stiff * step * (1 - np.sign(step) * z / most), -most, most)
        out[i] = z
    return out


def move(p, a, w, z, torque, n=SUB):
    """One DT of the wheel. Units: thousands of assist units, degrees, seconds."""
    strength, stiff, most, friction, damping, direct = p
    h = DT / n
    for _ in range(n):
        push = strength * (help_(torque) + direct * torque) - z * strength
        w_free = w + h * (push - damping * w)
        w = np.sign(w_free) * np.maximum(np.abs(w_free) - h * friction * strength, 0)
        step = w * h
        z = np.clip(z + stiff * step * (1 - np.sign(step) * z / most), -most, most)
        a = a + step
    return a, w, z


def misses(q):
    p = np.exp(q)
    z = tires(p, angle)[windows]
    a, w = angle[windows].copy(), rate[windows].copy()
    out = []
    for k in range(20):
        a, w, z = move(p, a, w, z, seen[np.maximum(windows + k, 0)], 4)
        out.append(a - angle[windows + k + 1])
    return np.array(out[4::5]).ravel()


fits = [least_squares(misses, np.log(g), loss="soft_l1", max_nfev=25) for g in ([1500, 0.15, 1.5, 0.3, 10, 0.3], [600, 0.1, 2.5, 0.2, 5, 0.1])]
best = min(fits, key=lambda f: f.cost)
P = np.exp(best.x)
still = np.abs(np.ptp(np.array([angle[windows + k] for k in range(21)]), axis=0))
print(f"{len(windows)} windows of 0.4 s. Fit: strength {P[0]:.0f}, tires {P[1]:.3f} per degree up to {P[2]:.2f}, friction {P[3]:.2f}, damping {P[4]:.1f}, direct {P[5]:.2f}")
print(f"typical miss after 0.4 s: {np.median(np.abs(misses(best.x)[-len(windows):])):.2f} degrees, while the wheel moved {np.median(still):.1f}")


def parked(P=P):
    def step(state, torque):
        return move(P, *state, torque)
    return step


def moving(speed):
    """The fit in wheel.py: torque = HOLD * angle + DAMPING * rate + FRICTION. No inertia in it, so a small one is added."""
    hold, damping, friction, inertia = float(np.interp(speed, wheel.SPEEDS, wheel.HOLD)), 0.018, 0.55, 0.0008

    def step(state, torque):
        a, w, z = state
        h = DT / 40
        for _ in range(40):
            free = w + h * (torque - hold * a - damping * w) / inertia
            w = np.sign(free) * max(abs(free) - h * friction / inertia, 0)
            a += h * w
        return a, w, z
    return step


def run(plant, speed, targets, damp=0.0, grow=None, late=1, **gains):
    old = {k: getattr(wheel, k) for k in gains}
    for k, v in gains.items():
        setattr(wheel, k, v)
    control, state, push = wheel.Wheel(3.0), (0.0, 0.0, 0.0), 0.0
    queue, out, before, w_seen = [0.0] * late, [], 0.0, 0.0
    for target in targets:
        a = round(state[0], 1)
        w_seen += 0.4 * ((a - before) / DT - w_seen)
        before = a
        want = float(np.clip(control.push(target, a, speed, DT) - damp * w_seen, -3, 3))
        g, s = grow or (4.0, 10.0)
        goal = 0.0 if want * push < 0 else want
        most = (s if want * push < 0 or abs(want) < abs(push) else g) * DT
        push += float(np.clip(goal - push, -most, most))
        queue.append(push)
        state = plant(state, queue.pop(0))
        out.append(state[0])
    for k, v in old.items():
        setattr(wheel, k, v)
    return np.array(out)


def judge(a, target):
    tail = a[-100:]
    return f"over by {max(0, (a * np.sign(target)).max() - abs(target)):4.1f}, last 2 s {np.ptp(tail):5.1f} wide"


if __name__ == "__main__":
    n = 400
    choices = {
        "as it is": {}, "push limit gone": {"grow": (1000, 1000)}, "grow 10, shrink 10": {"grow": (10, 10)}, "grow 15, shrink 15": {"grow": (15, 15)},
        "damping 0.02": {"damp": 0.02}, "damping 0.04": {"damp": 0.04}, "half P": {"P": 0.12},
        "damp .02 + grow 10": {"damp": 0.02, "grow": (10, 10)}, "damp .02 + grow 15": {"damp": 0.02, "grow": (15, 15)}, "damp .03 + grow 10": {"damp": 0.03, "grow": (10, 10)},
        "damp .02 grow 10 P .12": {"damp": 0.02, "grow": (10, 10), "P": 0.12}, "damp .04 + grow 15": {"damp": 0.04, "grow": (15, 15)},
    }
    for name, options in choices.items():
        kicked = [-16.0] * 100 + [10.0] * n
        parts = [f"parked, let go at -16: {judge(run(parked(), 0, kicked, **options)[100:], 10)}"]
        for target in (10, 15):
            parts.append(f"{target}: {judge(run(parked(), 0, [target] * n, **options), target)}")
        parts.append("60 mph, 5: " + judge(run(moving(27), 27, [5.0] * n, **options), 5))
        parts.append("30 mph, 8: " + judge(run(moving(13.4), 13.4, [8.0] * n, **options), 8))
        print(f"{name:24} " + " | ".join(parts), flush=True)
