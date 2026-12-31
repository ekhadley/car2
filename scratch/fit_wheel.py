"""Fit a model of the steering to hands-off pushes: uv run --no-project --with scipy --with numpy python scratch/fit_wheel.py data/DRIVE.control.csv [...]

Two stages, which the car's own messages let us fit separately:
1. motor: the torque that the computer sees -> assist. A curve, then a delay and a lag.
2. mechanics: assist -> how the wheel turns. Weight, friction, damping, and tires that twist and then slip.
"""
import csv
import os
os.environ["OPENBLAS_NUM_THREADS"] = "1"
import sys
from multiprocessing import Pool

import numpy as np
from scipy.optimize import least_squares

DT = 0.02
runs = []
for path in sys.argv[1:]:
    rows = [r for r in csv.DictReader(open(path)) if None not in r.values() and r["seen"] and r.get("turning")]
    runs.append({k: np.array([float(r[k]) for r in rows]) for k in ("time", "angle", "turning", "push", "hands", "seen", "assist", "asked")})
T, A, W, P, H, S, M = (np.concatenate([r[k] for r in runs]) for k in ("time", "angle", "turning", "push", "hands", "seen", "assist"))
M = M / 1000
active = np.convolve((np.abs(P) > 0.05) | (np.abs(W) > 3), np.ones(25), "same") > 0
steady = np.abs(np.diff(T, prepend=T[0]) - DT) < 0.01
starts = lambda n, every: np.array([i for i in range(10, len(T) - n - 1, every) if active[i:i + n].all() and steady[i - 9:i + n].all() and np.abs(A[i:i + n]).max() < 60])

# ---- 1. the motor
def curve(p, s):
    """No help below `dead`, then growing with the square and then straight."""
    dead, bend, slope = p
    x = np.maximum(np.abs(s) - dead, 0)
    return np.sign(s) * slope * (x - bend * (1 - np.exp(-x / bend)))

i = np.where(active)[0]; i = i[(i > 12) & (i < len(T) - 2)]
best = None
for late in range(0, 5):
    def lagged(q):
        d, tau = q[:3], q[3]
        target = curve(d, np.roll(S, late))
        k, out, y = 1 - np.exp(-DT / tau), np.empty(len(S)), 0.0
        for j in range(len(S)):
            y += k * (target[j] - y); out[j] = y
        return out
    f = least_squares(lambda q: (lagged(np.abs(q)) - M)[i], [0.3, 0.8, 2.5, 0.03], loss="soft_l1", f_scale=0.2, max_nfev=30)
    if best is None or f.cost < best[1].cost: best = late, f, lagged(np.abs(f.x))
late, f, model = best
print(f"motor: delay {late * 20} ms + lag {abs(f.x[3]) * 1000:.0f} ms, dead below {abs(f.x[0]):.2f} Nm, bend {abs(f.x[1]):.2f}, slope {abs(f.x[2]):.2f} per Nm. Miss {np.median(np.abs((model - M)[i])):.2f} typical, explains {100 * (1 - np.var((model - M)[i]) / np.var(M[i])):.0f}%")

# ---- 2. the mechanics. The reported assist is late itself, so the motor's real lag is found here, from when the wheel moves
N = 20
w0 = starts(N + 1, 6)
w0 = w0[[np.ptp(A[k:k + N]) > 0.7 for k in w0]]
real_a = np.array([A[w0 + k + 1] for k in range(N)]); real_w = np.array([W[w0 + k + 1] for k in range(N)])


def lag(x, tau):
    if tau == 0:
        return x
    k, out, y = 1 - np.exp(-DT / tau), np.empty(len(x)), 0.0
    for j in range(len(x)):
        y += k * (x[j] - y)
        out[j] = y
    return out


def tires(stiff, most):
    z, out = 0.0, np.empty(len(A))
    for j in range(len(A)):
        step = A[j] - A[j - 1] if j and steady[j] else 0.0
        z = min(most, max(-most, z + stiff * step * (1 - np.sign(step) * z / most)))
        out[j] = z
    return out


def simulate(q, F):
    gain, friction, damping, stiff, most, spring = q     # gain: degrees/s2 per 1000 assist units
    a, w, z = A[w0].copy(), W[w0].copy(), tires(stiff, most)[w0]
    pa, pw, h = [], [], DT / 4
    for k in range(N):
        for n in range(4):
            x = (n + 0.5) / 4
            free = w + h * gain * (F[w0 + k] * (1 - x) + F[w0 + k + 1] * x - z - spring * a - damping * w)
            w = np.sign(free) * np.maximum(np.abs(free) - h * gain * friction, 0)
            step = w * h
            z = np.clip(z + stiff * step * (1 - np.sign(step) * z / most), -most, most)
            a = a + step
        pa.append(a); pw.append(w)
    return np.array(pa), np.array(pw)


def fit(job):
    late, tau = job
    F = lag(np.roll(curve(np.abs(f.x[:3]), S), late), tau)
    def miss(q):
        a, w = simulate(np.exp(q), F)
        return np.concatenate([(a - real_a)[4::5].ravel(), 0.05 * (w - real_w)[4::5].ravel()])
    fits = [least_squares(miss, np.log(g), loss="soft_l1", max_nfev=25) for g in ([800, 0.3, 0.05, 0.15, 1.5, 0.01], [2500, 0.8, 0.01, 0.1, 2, 0.03])]
    m = min(fits, key=lambda x: x.cost)
    a, w = simulate(np.exp(m.x), F)
    return job, m.cost, np.exp(m.x), [(np.median(np.abs(a - real_a)[k]), np.median(np.abs(real_a[k] - A[w0]))) for k in (4, 9, 19)]


if __name__ == "__main__":
    with Pool(12) as pool:
        results = sorted(pool.map(fit, [(l, t) for l in (-2, -1, 0, 1) for t in (0, 0.02, 0.04)], chunksize=1), key=lambda r: r[1])
    for job, cost, q, misses in results[:4]:
        print(f"delay {job[0] * 20} ms, lag {job[1] * 1000:.0f} ms, cost {cost:.0f}: gain {q[0]:.0f}, friction {q[1]:.2f}, damping {q[2]:.4f}, tires {q[3]:.3f} up to {q[4]:.2f}, spring {q[5]:.4f}. Misses after 0.1, 0.2, 0.4 s: " + ", ".join(f"{m:.2f} of {o:.1f}" for m, o in misses))
    acc = np.gradient(W, T); j = i[np.abs(acc[i]) > 150]
    print(f"hands reading per wheel acceleration: {np.polyfit(acc[j], H[j], 1)[0] * 1000:.2f} Nm per 1000 deg/s2, correlation {np.corrcoef(acc[j], H[j])[0, 1]:.2f}")
