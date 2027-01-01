"""Compare models of how the steering wheel answers to torque, on drives that they were not fitted to.

    uv run --no-project --with scipy --with numpy --with numba python scratch/compare_models.py

Each model gets the measured torque of the hands and the measured help of the motor, starts from the measured angle and speed of the wheel, and has to predict the angle for the next second. So this tests the wheel and tires only, not the motor's lag or the controller.
Models:
    stay        the wheel doesn't move (for comparison)
    linear      inertia, damping, a force toward the center, a steady pull, no friction
    coulomb     the same friction whether it stands still or moves. This is the kind that fit_loop.py uses
    stick       more friction when it stands still than when it moves
    elastic     the friction gives a little, like a spring, before the wheel slides
    tires       elastic, and the force toward the center builds up late, as the tires roll
"""
import csv
import subprocess
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
from numba import njit
from scipy.optimize import least_squares

DATA = Path(__file__).parent.parent / "data"
DT, SUB, LENGTH = 0.02, 8, 50
MPH = 2.23694
BANDS = [(10, 18), (18, 35), (35, 50), (50, 75)]
# G, hands, centering, damping, friction, extra friction at rest, degrees of give, tire lag. A pull is fitted too
START = np.array([2500, 0.6, 0.05, 0.01, 0.2, 0.1, 0.3, 0.1])
USES = {"linear": (0, 1, 2, 3), "coulomb": (0, 1, 2, 3, 4), "stick": (0, 1, 2, 3, 4, 5), "elastic": (0, 1, 2, 3, 4, 6), "tires": (0, 1, 2, 3, 4, 6, 7)}
KIND = {"linear": 0, "coulomb": 0, "stick": 0, "elastic": 1, "tires": 1}


@njit(cache=True, nogil=True)
def simulate(hands, help_, angle, turning, p, pull, elastic):
    gain, share, spring, damping, friction, extra, give, lag = p
    out = np.empty_like(angle)
    d = DT / SUB
    for n in range(len(angle)):
        a, w = angle[n, 0], turning[n, 0]
        late = a - w * lag
        start = share * hands[n, 0] + help_[n, 0] - spring * late - pull
        grip = min(friction, max(-friction, start)) if abs(w) < 2 else np.sign(w) * friction
        for i in range(angle.shape[1]):
            out[n, i] = a
            for s in range(SUB):
                late = a if lag <= 0 else late + min(1.0, d / lag) * (a - late)
                force = share * hands[n, i] + help_[n, i] - spring * late - pull
                slow = 1 + d * gain * damping   # damping is solved for the end of the step, so that it can't blow up
                if elastic:
                    grip += friction / give * w * d * (1 - grip * np.sign(w) / friction)
                    grip = min(friction, max(-friction, grip))
                    w = (w + d * gain * (force - grip)) / slow
                else:
                    free = w + d * gain * force
                    hold = d * gain * (friction + extra * np.exp(-abs(w) / 2))
                    w = np.sign(free) * max(abs(free) - hold, 0.0) / slow
                a += d * w
    return out


def from_control(name):
    """Drives with the new program. During tests with a push, the hands and the help are apart."""
    rows = [r for r in csv.DictReader(open(DATA / name)) if None not in r.values() and all(r[k] for k in ("angle", "turning", "hands", "assist", "speed"))]
    return {k: np.array([float(r[k]) for r in rows]) for k in ("time", "angle", "turning", "hands", "assist", "speed")} | {"mode": np.array([r["mode"] for r in rows])}


def from_bus(name):
    """Drives without a push, straight from the car's messages, brought to 50 a second."""
    text = subprocess.run(["grep", "-E", " (025|260|0B4) ", str(DATA / name)], capture_output=True, text=True, check=True).stdout
    t, v = {"025": [], "260": [], "0B4": []}, {"025": [], "260": [], "0B4": []}
    signed = lambda x, bits: x - (1 << bits) if x >> (bits - 1) else x
    for line in text.splitlines():
        clock, i, data = line.split()[:3]
        b = bytes.fromhex(data)
        t[i].append(float(clock))
        v[i].append({"025": lambda: (signed((b[0] << 8 | b[1]) & 0xFFF, 12) * 1.5 + signed(b[4] >> 4, 4) * 0.1 + 2.4, signed((b[4] & 15) << 8 | b[5], 12)),
                     "260": lambda: (signed(b[1] << 8 | b[2], 16) / 100, signed(b[5] << 8 | b[6], 16)), "0B4": lambda: ((b[5] << 8 | b[6]) * 0.01 / 3.6, 0)}[i]())
    clock = np.arange(max(x[0] for x in t.values()), min(x[-1] for x in t.values()), DT)
    pick = {i: np.array(v[i], float)[np.clip(np.searchsorted(t[i], clock, side="right") - 1, 0, None)] for i in t}
    return {"time": clock, "angle": pick["025"][:, 0], "turning": pick["025"][:, 1], "hands": pick["260"][:, 0], "assist": pick["260"][:, 1], "speed": pick["0B4"][:, 0], "mode": np.full(len(clock), "pass")}


def windows(drive, band, tests=False, most=250):
    """Pieces of one second in which the wheel really moved."""
    starts = []
    for i in range(0, len(drive["time"]) - LENGTH, 25):
        s = slice(i, i + LENGTH)
        v, a = drive["speed"][s] * MPH, drive["angle"][s]
        testing = np.isin(drive["mode"][s], ("angle", "push"))
        if v.min() >= band[0] and v.max() < band[1] and np.ptp(a) > 1.0 and np.abs(a).max() < 40 and drive["time"][i + LENGTH - 1] - drive["time"][i] < 1.1 and (testing.all() if tests else not testing.any()):
            starts.append(i)
    if len(starts) > most:
        starts = [starts[j] for j in np.linspace(0, len(starts) - 1, most).astype(int)]
    cut = lambda k: np.array([drive[k][i:i + LENGTH] for i in starts]).reshape(-1, LENGTH)
    return cut("hands"), cut("assist") / 1000, cut("angle"), cut("turning")


def full(model, q):
    p = START.copy()
    p[4:] = 1e-6, 0, 1, 0
    p[list(USES[model])] = np.exp(np.clip(q[:-1], -12, 12))
    p[0], p[6], p[7] = min(p[0], 2e4), max(p[6], 0.02), min(p[7], 1.0)
    return p, q[-1]


def errors(model, q, w):
    return simulate(*w, *full(model, q), KIND[model]) - w[2]


def fit(model, w):
    first = np.append(np.log(START[list(USES[model])]), 0.0)
    tries = [least_squares(lambda q: errors(model, q, w)[:, 5::5].ravel(), first + np.append(np.full(len(first) - 1, 0.0) + np.eye(len(first))[0][:-1] * np.log(g), 0), loss="soft_l1", diff_step=1e-3, max_nfev=40) for g in (0.3, 1, 3)]
    return min(tries, key=lambda f: f.cost).x


def fit_shared(model, drives):
    """One wheel for several drives, but a pull for each. The pull it returns is their average."""
    n = len(USES[model])
    miss = lambda q: np.concatenate([errors(model, np.append(q[:n], q[n + i]), w)[:, 5::5].ravel() for i, w in enumerate(drives)])
    tries = [least_squares(miss, np.concatenate([np.log(START[list(USES[model])]) + np.eye(n)[0] * np.log(g), np.zeros(len(drives))]), loss="soft_l1", diff_step=1e-3, max_nfev=60) for g in (0.3, 1, 3)]
    q = min(tries, key=lambda f: f.cost).x
    return np.append(q[:n], q[n:].mean())


def refit_pull(model, q, w):
    """Learn the steady pull alone and keep the rest."""
    x = least_squares(lambda x: errors(model, np.append(q[:-1], x), w)[:, 5::5].ravel(), q[-1:], loss="soft_l1", diff_step=1e-3).x
    return np.append(q[:-1], x)


def score(e):
    return float(np.sqrt((e[:, -1] ** 2).mean()))   # degrees, one second ahead


if __name__ == "__main__":
    begin = time.time()
    drives = {"30 out": from_bus("can_2026-12-30_11-33-31_drivelog.log"), "30 back": from_bus("can_2026-12-30_14-33-18_drivelog.log"), "31 early": from_bus("can_2026-12-31_07-45-56_drivelog.log"),
              "31 out": from_control("drive_2026-12-31_10-23-55.control.csv"), "31 roll": from_control("drive_2026-12-31_10-48-04.control.csv"), "31 home": from_control("drive_2026-12-31_10-55-18.control.csv")}
    print(f"loaded in {time.time() - begin:.0f} s")
    stay = lambda w: score(w[2][:, :1] - w[2])
    pool = ThreadPoolExecutor(8)

    print("\nHANDS OFF, 10 to 17 mph, pushes and held angles. Typical miss in degrees one second ahead")
    parts = {k: windows(drives[k], (5, 22), tests=True) for k in ("31 out", "31 roll", "31 home")}
    print("pieces:", {k: len(w[0]) for k, w in parts.items()}, "The start of a new drive is its first 6 pieces, about 4 seconds, and the score is for the rest of it")
    split = lambda w, n: (tuple(x[:n] for x in w), tuple(x[n:] for x in w))
    results = {m: [] for m in USES}
    for new in parts:
        old = [parts[k] for k in parts if k != new]
        begun, rest = split(parts[new], 6)
        print(f"  new drive {new}: stay {stay(rest):.2f}")
        for model, q in zip(USES, pool.map(lambda m: fit_shared(m, old), USES)):
            again = refit_pull(model, q, begun)
            results[model].append([score(errors(model, x, rest)) for x in (q, again, refit_pull(model, q, rest), fit(model, rest))])
            print(f"    {model:9s} as it was {results[model][-1][0]:.2f}   pull from the start {results[model][-1][1]:.2f}   best pull {results[model][-1][2]:.2f}   everything fitted to it {results[model][-1][3]:.2f}   pull {q[-1]:+.2f} -> {again[-1]:+.2f}, friction {full(model, q)[0][4]:.2f}, centering {full(model, q)[0][2]:.3f}")
    print("  average over the three:", {m: np.round(np.mean(r, axis=0), 2).tolist() for m, r in results.items()})

    for band in BANDS[1:]:
        w = {k: windows(d, band) for k, d in drives.items() if k != "31 roll"}
        w = {k: x for k, x in w.items() if len(x[0]) >= 25}
        print(f"\nETHAN STEERING, {band[0]} to {band[1]} mph. pieces:", {k: len(x[0]) for k, x in w.items()})
        print("  stay     ", {k: round(stay(x), 2) for k, x in w.items()})
        jobs = {(m, k): pool.submit(fit, m, w[k]) for m in USES for k in w}
        fits = {key: job.result() for key, job in jobs.items()}
        for m in USES:
            own = np.mean([score(errors(m, fits[m, k], w[k])) for k in w])
            other = np.mean([score(errors(m, fits[m, j], w[k])) for k in w for j in w if j != k])
            pull = np.mean([score(errors(m, refit_pull(m, fits[m, j], w[k]), w[k])) for k in w for j in w if j != k])
            print(f"  {m:9s} fitted to the same drive {own:.2f}   to another drive {other:.2f}   to another, only the pull learned again {pull:.2f}")
        for k in w:
            p, pull = full("elastic", fits["elastic", k])
            print(f"     elastic, {k:8s} centering {p[2]:.3f} friction {p[4]:.2f} gain {p[0]:.0f} hands {p[1]:.2f} damping {p[3]:.4f} give {p[6]:.2f} pull {pull:+.2f}")
    print(f"\n{time.time() - begin:.0f} s")
