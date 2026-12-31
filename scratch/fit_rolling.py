"""Fit the rolling wheel, and find gains for it: uv run --no-project --with scipy --with numpy python scratch/fit_rolling.py data/DRIVE.control.csv

1. The motor's help at each speed, compared with the parked curve in wheel.py, from the whole drive.
2. The wheel's weight, friction, damping, the force that centers it, and a steady pull, from the hands-off tests of measure_rolling.py in it.
3. The controller in wheel.py on that model, with the ESP's push limit, the motor's lag and the laptop's delay, for many gains.
"""
import csv
import itertools
import os
os.environ["OPENBLAS_NUM_THREADS"] = "1"
import sys
from multiprocessing import Pool
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares

sys.path.insert(0, str(Path(__file__).parent.parent / "live"))
import wheel

DT = 0.02
rows = [r for r in csv.DictReader(open(sys.argv[1])) if None not in r.values() and r["seen"] and r["turning"]]
col = lambda k: np.array([float(r[k]) for r in rows])
T, A, W, P, H, S, V, M = (col(k) for k in ("time", "angle", "turning", "push", "hands", "seen", "speed", "assist"))
M = M / 1000
mode = np.array([r["mode"] for r in rows])
parked_curve = lambda s: wheel.motor_help(s, 0)


def lag(x, tau):
    k, out, y = 1 - np.exp(-DT / tau), np.empty(len(x)), 0.0
    for j in range(len(x)):
        y += k * (x[j] - y)
        out[j] = y
    return out


full = lag(parked_curve(S), 0.05)
bins = np.array([0, 1, 5, 8, 11, 14, 17, 20, 24, 28.5])
speeds, share = [], []
for a, b in zip(bins, bins[1:]):
    m = (V >= a) & (V < b) & (np.abs(full) > 0.4) & (np.abs(full) < 4)
    still = m & (np.abs(W) < 8)
    if still.sum() > 40:
        speeds.append(float(V[still].mean())); share.append(float((M[still] * full[still]).sum() / (full[still] ** 2).sum()))
        turning = m & (np.abs(W) > 25)
        print(f"{speeds[-1] * 2.237:4.0f} mph: help is {share[-1]:.2f} of parked with a still wheel ({still.sum() / 50:.0f} s)" + (f", {(M[turning] * full[turning]).sum() / (full[turning] ** 2).sum():.2f} while it turns fast" if turning.sum() > 40 else ""))

runs, now = [], None
for i in range(len(rows)):
    if mode[i] in ("push", "angle"):
        if now is None: now = i
    elif now is not None:
        if i - now > 150: runs.append((now + 45, i))
        now = None
print("hands-off tests:", len(runs))
N = 15
w0 = np.concatenate([np.arange(a, b - N - 1, 2) for a, b in runs])
real_a = np.array([A[w0 + k + 1] for k in range(N)]); real_w = np.array([W[w0 + k + 1] for k in range(N)])
scale = np.interp(V, speeds, share)


def simulate(q, tau):
    gain, friction, damping, spring, pull = np.exp(q[0]), np.exp(q[1]), np.exp(q[2]), np.exp(q[3]), q[4]
    F = scale * lag(parked_curve(S), tau)
    a, w, pa, pw, h = A[w0].copy(), W[w0].copy(), [], [], DT / 4
    for k in range(N):
        for n in range(4):
            x = (n + .5) / 4
            free = w + h * gain * (F[w0 + k] * (1 - x) + F[w0 + k + 1] * x - spring * a - pull - damping * w)
            w = np.sign(free) * np.maximum(np.abs(free) - h * gain * friction, 0)
            a = a + h * w
        pa.append(a); pw.append(w)
    return np.array(pa), np.array(pw)


def fit(tau):
    miss = lambda q: np.concatenate([(simulate(q, tau)[0] - real_a)[2::4].ravel(), 0.05 * (simulate(q, tau)[1] - real_w)[2::4].ravel()])
    fits = [least_squares(miss, g, loss="soft_l1", max_nfev=60) for g in ([7, -1.2, -5, -3.5, 0.1], [8.5, -0.7, -4, -3, 0.0])]
    f = min(fits, key=lambda f: f.cost)
    return tau, f.cost, f.x


MPS = 12.5 / 2.237


def drive(job):
    """Steps, a moving target, and a knock, with this model of the wheel. Lower is better."""
    gains, (gain, friction, damping, spring, pull), tau, sw = job
    for k, v in gains.items():
        setattr(wheel, k, v)
    score = {}
    for heavier in (1.0, 0.7, 1.5):   # the gain of the real wheel may be off by that much
        c = wheel.Wheel(3.0)
        a = w = push = motor = acc = 0.0
        queue, off, late, track = [0.0], [], [], []
        for i in range(900):
            t = i * DT
            want = 0 if t < 1 else 5 if t < 3 else -5 if t < 5 else 0 if t < 7 else 4 * np.sin((t - 7) * np.pi / 2) if t < 13 else 0
            if abs(t - 14) < 1e-6: a += 12
            asked = c.push(float(want), round(a, 1), round(w), MPS, DT)
            goal = 0.0 if asked * push < 0 else asked
            push += float(np.clip(goal - push, -15 * DT, 15 * DT))
            queue.append(push); use = queue.pop(0)
            for _ in range(8):
                h = DT / 8
                seen = use - sw * acc
                motor += h / tau * (float(np.interp(MPS, speeds, share)) * float(parked_curve(seen)) - motor)
                free = w + h * gain * heavier * (motor - spring * a - pull - damping * w)
                new = np.sign(free) * max(abs(free) - h * gain * heavier * friction, 0)
                acc += 0.3 * ((new - w) / h - acc); w = new; a += h * w
            track.append(a); off.append(abs(a - c.target))
        track = np.array(track)
        over = max(track[50:150].max() - 5, -5 - track[150:250].min(), 0)
        rest = max(np.ptp(track[110:150]), np.ptp(track[210:250]), np.ptp(track[300:350]), np.ptp(track[850:900]))
        score[heavier] = (np.mean(off), over, rest, np.mean(off[350:650]))
    return gains, score


if __name__ == "__main__":
    with Pool(12) as pool:
        tau, cost, q = min(pool.map(fit, (0.005, 0.015, 0.03, 0.045, 0.06)), key=lambda r: r[1])
        p = (*np.exp(q[:4]), q[4])
        a, w = simulate(q, tau)
        print(f"wheel: motor lag {tau * 1000:.0f} ms, gain {p[0]:.0f} deg/s2 per 1000 units, friction {p[1]:.2f}, damping {p[2]:.4f}, centering {p[3]:.3f} per degree, pull {p[4]:+.2f}")
        for k in (4, 9, 14):
            print(f"   after {(k + 1) * DT:.1f} s it misses by {np.median(np.abs(a - real_a)[k]):.2f}, 90%: {np.quantile(np.abs(a - real_a)[k], .9):.2f} degrees. The wheel moved {np.median(np.abs(real_a[k] - A[w0])):.2f}, 90%: {np.quantile(np.abs(real_a[k] - A[w0]), .9):.2f}")
        wheel.HELP_SPEEDS, wheel.HELP = speeds, share
        tau = max(tau, 0.02)
        grid = [{"KP": kp, "KD": kd, "KI": ki, "KF": kf, "KH": kh, "LEAD": lead} for kp, kd, ki, kf, kh, lead in itertools.product((0.04, 0.08, 0.12, 0.18, 0.25), (0.005, 0.01, 0.02, 0.035), (0.2, 0.6), (0, 0.3), (0.03,), (0.03, 0.06))]
        grid.insert(0, {"KP": 0.25, "KD": 0.035, "KI": 1.0, "KF": 1.2, "KH": 0.1, "LEAD": 0.06})
        done = pool.map(drive, [(g, p, tau, 0.00049) for g in grid], chunksize=4)
    show = lambda g, s: print(" ".join(f"{k}={v}" for k, v in g.items()), " | ".join(f"x{h}: off {x[0]:.2f}, over {x[1]:.1f}, still moving {x[2]:.1f}, following {x[3]:.2f}" for h, x in s.items()))
    print("used today:"); show(*done[0])
    print("best:")
    for g, s in sorted(done[1:], key=lambda d: sum(x[0] + 0.3 * x[1] + 0.3 * x[2] for x in d[1].values()))[:8]:
        show(g, s)
