"""A model of the rolling wheel, to try the controller in live/wheel.py at the desk:

    python tools/bench.py fit [DRIVE ...]       fit the model to the tests in these drives (all of them), and save it in tools/wheel_model.json
    python tools/bench.py check                 is the model any good? Fits it to all drives but one, and predicts that one
    python tools/bench.py score [KP=0.2 ...]    run the controller on the model, as it is and with these settings. ESP_RATE=40 lets the push change by 40 Nm per second, which would need a change in core.c
    python tools/bench.py search [SECONDS]      look for better settings (30)

The model: the torque that the car's computer sees -> the motor's help, by the curve in wheel.py and late by a lag -> the wheel. The wheel has friction, which grows with the motor's force, damping, a force toward the center, and a steady pull that differs from test to test. While it speeds up, its own weight shows at the torque sensor. The road shakes it: as much as the predictions of the recorded tests are off.
Friction that grows with the force predicted drives that it wasn't fitted to better than friction that is stronger at rest, in 3 of 3 drives.
It is as good as the tests behind it, and says at which speeds those were. A score for another speed is a guess.
Predicting each drive of 2026-12-31 from the two others, it put the three versions of the controller in the right order, but its overshoot was mostly too small: 6.4, 4.7 and 0.4 degrees, where the wheel did 9.5, 4.8 and 1.9. So use it to compare settings, and not to say how far the wheel will overshoot.
data/DRIVE.settings.jsonl says which code and settings a drive was made with, and check runs that same code. Help is in thousands of the units that the car reports, as in wheel.py.
"""
import json
import os
import subprocess
import types
os.environ["OPENBLAS_NUM_THREADS"] = "1"
import sys
import time
from multiprocessing import Pool
from pathlib import Path

import numpy as np
from numba import njit
from scipy.optimize import least_squares

from logs import DATA, MPH, PROJECT, Drive, clock, drives
import wheel

MODEL = Path(__file__).parent / "wheel_model.json"
# deg/s² per help, help, share of the motor's help, help per deg/s, help per degree, seconds that the angle arrives late, seconds over which the car evens out the turning speed that it reports
NAMES = ("gain", "friction", "load", "damping", "spring", "late", "evened")
LOW = (300, 0.01, 0.001, 1e-5, 1e-4, 1e-4, 0.001)
HIGH = (30000, 1.0, 0.6, 0.1, 0.3, 0.06, 0.15)
STARTS = ((3000, 0.2, 0.1, 0.004, 0.03, 0.01, 0.03), (9000, 0.27, 0.18, 0.004, 0.03, 0.002, 0.023), (1500, 0.3, 0.05, 0.008, 0.02, 0.005, 0.02), (12000, 0.15, 0.3, 0.008, 0.03, 0.01, 0.04))
DT, SUB = 0.02, 8         # seconds between decisions, and steps of the model in each
AHEAD = 25                # decisions that a prediction in the fit covers: 0.5 s
WEIGHT = 0.0007           # Nm at the sensor per deg/s² of the wheel, measured in the tests of 2026-12-31, 10:56, at 11 to 17 mph
MESSAGE = 0.013           # seconds that the car's torque message is old when it is read, measured against the ESP. The model is fitted to that message, so everything in the loop is this much later than the fit says
MOTOR_LAG = 0.035         # seconds. 30 to 45 fit the help that the car reported in the rolling tests best
SHAKE_TIME = 0.1          # seconds. An agent's guess
wheel.ESP_RATE = 15.0     # Nm per second, how fast the push may change, as in core.c. It is kept with the other settings
SETTINGS = ("KP", "KD", "KI", "LEAD", "MAX_RATE", "MAX_ACC", "ESP_RATE")
RANGES = {"KP": (0.03, 0.4), "KD": (0.0, 0.04), "KI": (0.05, 1.5), "LEAD": (0.0, 0.08), "MAX_RATE": (15, 40), "MAX_ACC": (30, 200)}


@njit(cache=True)
def turn(a, w, help_, p, bias):
    """One step of the wheel, DT / SUB long."""
    gain, friction, load, damping, spring = p[0], p[1], p[2], p[3], p[4]
    d = DT / SUB
    free = w + d * gain * (help_ - spring * a - bias - damping * w)
    new = np.sign(free) * max(abs(free) - d * gain * (friction + load * abs(help_)), 0.0)
    return a + d * new, new


@njit(cache=True)
def next_shake(before, size):
    """What the road does to the wheel in the next decision, in help. It changes over about SHAKE_TIME, and is of this size on average (standard deviation)."""
    keep = np.exp(-DT / SHAKE_TIME)
    return keep * before + np.sqrt(1 - keep ** 2) * size * np.random.normal() if size > 0 else 0.0


@njit(cache=True)
def predict(A, W, M, begins, bias, p, shake=0.0):
    """From the measured angle and speed at each of these rows, and the help after it: the angle and the reported turning speed for the next AHEAD rows."""
    out = np.empty((2, len(begins), AHEAD))
    late, road = p[5] / DT, 0.0
    for n in range(len(begins)):
        i = begins[n]
        a, w, reported = A[i], (A[i + 1] - A[i - 1]) / (2 * DT), W[i]
        for k in range(AHEAD):
            road = next_shake(road, shake)
            for s in range(SUB):
                x = i + k + s / SUB - late
                j = int(np.floor(x))
                a, w = turn(a, w, M[j] + (M[j + 1] - M[j]) * (x - j) + road, p, bias[n])
                reported += DT / SUB / p[6] * (w - reported)
            out[0, n, k], out[1, n, k] = a, reported
    return out


@njit(cache=True)
def motor(seen, share, pushes, helps):
    """The help that follows from the torque that the car saw. What the car reports itself is noisier."""
    out, now = np.empty(len(seen)), 0.0
    for i in range(len(seen)):
        now += (1 - np.exp(-DT / MOTOR_LAG)) * (np.sign(seen[i]) * np.interp(abs(seen[i]), pushes, helps) * share[i] - now)
        out[i] = now
    return out


class Tests:
    """All tests with a rolling wheel and the hands off, in these drives."""

    def __init__(self, names):
        curve = wheel.motor_help(wheel.PUSHES, 0)
        self.A, self.W, self.M, self.begins, self.test, self.of, self.speeds = [], [], [], [], [], [], []
        offset = 0
        for name in names:
            d = Drive(name)
            for test in d.tests():
                a, b = test.rows.start + 10, test.hands_off
                if np.nanmin(d["speed"][a:b]) < 2 or b - a < 100:
                    continue
                part = slice(a - 5, b)
                self.A.append(d["angle"][part]); self.W.append(d["turning"][part]); self.M.append(motor(d["seen"][part], np.interp(d["speed"][part], wheel.HELP_SPEEDS, wheel.HELP), wheel.PUSHES, curve))
                n = len(self.A[-1])
                self.begins.append(offset + np.arange(5, n - AHEAD - 2, 3))
                self.test.append(np.full(len(self.begins[-1]), len(self.of)))
                self.of.append((d, test)); self.speeds.append(float(np.nanmean(d["speed"][a:b])))
                offset += n
        self.A, self.W, self.M, self.begins, self.test = (np.concatenate(x) if x else np.array([]) for x in (self.A, self.W, self.M, self.begins, self.test))
        if len(self.begins):
            at = self.begins[:, None] + 1 + np.arange(AHEAD)
            self.real = np.array([self.A[at], self.W[at]])


def fit(tests, starts=STARTS):
    """The best model for these tests: its values, a steady pull for each test, and what is left as cost."""
    def miss(q):
        p = np.exp(q[:len(NAMES)])
        off = predict(tests.A, tests.W, tests.M, tests.begins, q[len(NAMES):][tests.test], p) - tests.real
        return np.concatenate([off[0][:, 4::5].ravel(), 0.03 * off[1][:, 4::5].ravel()])
    low, high = [*np.log(LOW), *[-2] * len(tests.of)], [*np.log(HIGH), *[2] * len(tests.of)]
    fits = [least_squares(miss, [*np.log(s), *[0.05] * len(tests.of)], bounds=(low, high), loss="soft_l1", diff_step=1e-3, max_nfev=60) for s in starts]
    best = min(fits, key=lambda f: f.cost)
    return np.exp(best.x[:len(NAMES)]), best.x[len(NAMES):], best.cost


def shake_of(tests, p, bias):
    """How much the road shakes the wheel: the size at which shaken predictions are as far from the smooth one as the real wheel is, 0.5 s ahead."""
    smooth = predict(tests.A, tests.W, tests.M, tests.begins, bias[tests.test], p)[0]
    real = np.abs(tests.real[0] - smooth)[:, -1].mean()
    sizes = np.linspace(0.02, 0.6, 30)
    off = [np.abs(predict(tests.A, tests.W, tests.M, tests.begins, bias[tests.test], p, size)[0] - smooth)[:, -1].mean() for size in sizes]
    return float(np.interp(real, np.maximum.accumulate(off), sizes))


def show(p):
    return ", ".join(f"{name} {value:.3g}" for name, value in zip(NAMES, p))


@njit(cache=True)
def move(state, asked, p, bias, road, rate, share, pushes, helps):
    """The car for one decision: the ESP brings the push to what is asked, the motor follows, the wheel turns. state: angle, speed, help, push, how fast the wheel speeds up, reported speed, what was asked for before."""
    a, w, motor, push, acc, reported, before_this = state
    for s in range(SUB):
        d = DT / SUB
        command = asked if s >= 2 else before_this   # the new one takes about 5 ms to arrive
        goal = 0.0 if command * push < 0 else command
        push += min(rate * d, max(-rate * d, goal - push))
        seen = push - WEIGHT * acc
        motor += d / MOTOR_LAG * (np.sign(seen) * np.interp(abs(seen), pushes, helps) * share - motor)
        before = w
        a, w = turn(a, w, motor + road, p, bias)
        acc += 0.25 * ((w - before) / d - acc)
        reported += d / p[6] * (w - reported)
    return a, w, motor, push, acc, reported, asked


HELPS = wheel.motor_help(wheel.PUSHES, 0)


def drive(wanted, p, bias, speed, shake, start=0.0, knock=None, code=wheel, controller=None):
    """The real controller on the model. code: the module wheel, or an older version of it. controller: a Wheel to go on with, which then has what it learned. wanted: the wanted angle at every decision. Returns the angle and the controller's own moving target."""
    controller = controller or code.Wheel(3.0)
    controller.release(start)
    share = float(np.interp(speed, wheel.HELP_SPEEDS, wheel.HELP))
    state, angles, targets, seen = (start, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0), [], [], [(start, 0.0)] * 5
    delay, road = (p[5] + MESSAGE) / DT, 0.0
    for i, goal in enumerate(wanted):
        if i == knock:
            state = (state[0] + 8, *state[1:])
        seen.append((state[0], state[5]))
        j = int(delay)
        x = delay - j
        angle, turning = ((1 - x) * seen[-1 - j][k] + x * seen[-2 - j][k] for k in (0, 1))
        asked = controller.push(float(goal), round(angle, 1), round(turning), speed, DT, min(1.0, (i + 1) * DT))
        road = next_shake(road, shake)
        state = move(state, asked, p, bias, road, wheel.ESP_RATE, share, wheel.PUSHES, HELPS)
        angles.append(state[0]); targets.append(controller.target)
    return np.array(angles), np.array(targets)


def steps_of(size):
    return np.repeat([0, size, -size, 0], (60, 100, 100, 100)).astype(float)


def overshoot(angles, wanted):
    """The most that it went past each new wanted value, from when that was asked for."""
    at = [0, *(np.flatnonzero(np.diff(wanted)) + 1), len(wanted)]
    return [max(0.0, float((np.sign(wanted[a] - wanted[a - 1]) * (angles[a:b] - wanted[a])).max())) for a, b in zip(at[1:], at[2:])]


@njit(cache=True)
def seed(number):
    np.random.seed(number)   # numba has a random generator of its own


def judge(job):
    """How well these settings do on each of the models. Degrees, lower is better."""
    settings, models, speed = job
    for key, value in settings.items():
        setattr(wheel, key, value)
    over, off, busy, back = [], [], [], []
    t = np.arange(500) * DT
    curve = 4 * np.sin(np.pi * np.maximum(t - 1.2, 0) / 2)
    seed(0)   # the same road for all settings
    for p, bias, shake in models:
        for heavier in (0.7, 1.0, 1.4):   # the real gain may be off by that much
            q = np.array([p[0] * heavier, *p[1:]])
            for size in (5.0, 10.0):
                wanted = steps_of(size)
                a, _ = drive(wanted, q, bias, speed, shake)
                over += overshoot(a, wanted)
                off += [abs(a[i - 25:i] - wanted[i - 1]).mean() for i in (160, 260, 360)]
            a, target = drive(curve, q, bias, speed, shake)
            busy.append(np.abs(a - curve)[80:].mean())
            a, _ = drive(np.zeros(250), q, bias, speed, shake, knock=80)
            back.append(np.abs(a[130:]).mean())
    return {"overshoot": np.mean(over), "worst overshoot": np.max(over), "off at the end": np.mean(off), "off in a curve": np.mean(busy), "off after a knock": np.mean(back)}


def total(result):
    return result["overshoot"] + 0.3 * result["worst overshoot"] + result["off at the end"] + result["off in a curve"] + result["off after a knock"]


def line(result):
    return f"score {total(result):.2f}: " + ", ".join(f"{k} {v:.1f}" for k, v in result.items())


def code_of(used):
    """live/wheel.py as it was in that commit, with these settings."""
    module = types.ModuleType("wheel_then")
    exec(subprocess.run(["git", "show", f"{used['commit']}:live/wheel.py"], cwd=PROJECT, capture_output=True, text=True, check=True).stdout, module.__dict__)
    module.__dict__.update({k: v for k, v in used.items() if k.isupper()})
    return module


def compare_closed_loop(tests, p, shake):
    """The tests again, with the controller on the model from the start. Only for drives whose code and settings are known."""
    real_all, model_all = [], []
    for (d, test), speed in zip(tests.of, tests.speeds):
        path = DATA / f"{d.name}.settings.jsonl"
        if test.kind != "angle" or not path.exists():
            continue
        code = code_of([s for s in map(json.loads, open(path)) if s["t"] <= d.t[test.rows.start]][-1])
        a, b = test.rows.start, test.hands_off
        target, wanted = d["target"][a:b], np.empty(b - a)
        begins = [0]   # when each new value was asked for: when the target starts to move away from the old one
        for (i, old), (j, _) in zip(test.steps, test.steps[1:]):
            begins.append(i - a + int(np.flatnonzero(np.abs(target[i - a:] - old) > 0.05)[0]))
        first = target[25]
        moving = np.flatnonzero(np.abs(target[25:] - first) > 0.05)[0] + 25
        begins = [moving, *begins[1:]]
        wanted[:moving] = first
        for (_, value), x, y in zip(test.steps, begins, [*begins[1:], len(wanted)]):
            wanted[x:y] = value
        start, pulls = float(d["angle"][a]), np.linspace(-0.4, 0.4, 17)   # the road's pull in that test isn't known, so the one that fits best
        bias = min(pulls, key=lambda pull: np.abs(drive(wanted, p, pull, speed, 0.0, start, code=code)[0] - d["angle"][a:b]).mean())
        seed(0)
        model = [overshoot(drive(wanted, p, bias, speed, shake, start, code=code)[0], wanted) for _ in range(30)]
        real = overshoot(d["angle"][a:b], wanted)
        real_all += real; model_all += np.concatenate(model).tolist()
        print(f"    {clock(d.t[a])}, {speed * MPH:.0f} mph: overshot by {', '.join(f'{x:.1f}' for x in real)}, and on the model by {', '.join(f'{x:.1f}' for x in np.mean(model, 0))} on average, up to {', '.join(f'{x:.1f}' for x in np.quantile(model, 0.9, axis=0))} in one of 10")
    if real_all:
        print(f"    average overshoot {np.mean(real_all):.1f}, on the model {np.mean(model_all):.1f}")


def check():
    names = [n for n in drives() if len(Tests([n]).begins)]
    for left_out in names:
        others = Tests([n for n in names if n != left_out])
        p, bias, _ = fit(others)
        shake = shake_of(others, p, bias)
        tests = Tests([left_out])
        def off(bias):
            return predict(tests.A, tests.W, tests.M, tests.begins, bias[tests.test], p) - tests.real
        pull = least_squares(lambda b: off(b)[0][:, 4::5].ravel(), np.zeros(len(tests.of)), loss="soft_l1", diff_step=1e-2).x   # the road's pull is new in every test
        found, still = np.abs(off(pull)[0]), np.abs(tests.real[0] - tests.A[tests.begins][:, None])
        print(f"{left_out}, {len(tests.of)} tests at {min(tests.speeds) * MPH:.0f} to {max(tests.speeds) * MPH:.0f} mph, predicted by a model of the others: {show(p)}")
        for k in (4, 9, 24):
            print(f"    {(k + 1) * DT:.1f} s ahead: off by {found[:, k].mean():.2f} degrees on average. The wheel moved by {still[:, k].mean():.2f}")
        compare_closed_loop(tests, p, shake)


def load():
    saved = json.loads(MODEL.read_text())
    print(f"model of {saved['tests']} tests at {saved['mph'][0]} to {saved['mph'][1]} mph, fitted on {saved['date']}")
    return [(np.array(p), b, shake) for p, b, shake in saved["models"]], saved["speed"]


if __name__ == "__main__":
    what, *rest = sys.argv[1:] or ["help"]
    began = time.time()
    if what == "fit":
        tests = Tests([r.split(".")[0] for r in rest] or drives())
        p, bias, cost = fit(tests)
        print(f"{len(tests.of)} tests: {show(p)}. Pulls {np.round(bias, 2)}")
        shake = shake_of(tests, p, bias)
        print(f"the road shakes the wheel by {shake:.2f} of help")
        models = [(p.tolist(), float(np.median(bias)), shake)]
        for n in range(len(tests.of)):   # and without each one of the tests, to see how much that changes
            keep = tests.test != n
            part = Tests([])
            part.A, part.W, part.M, part.begins, part.test, part.of, part.real = tests.A, tests.W, tests.M, tests.begins[keep], tests.test[keep], tests.of, tests.real[:, keep]
            models.append((fit(part, [p])[0].tolist(), float(np.median(bias)), shake))
        spread = np.array([m[0] for m in models[1:]])
        print("without any one test:", ", ".join(f"{name} {low:.3g} to {high:.3g}" for name, low, high in zip(NAMES, spread.min(0), spread.max(0))))
        MODEL.write_text(json.dumps({"date": time.strftime("%Y-%m-%d"), "drives": sorted({d.name for d, _ in tests.of}), "tests": len(tests.of), "mph": [round(min(tests.speeds) * MPH), round(max(tests.speeds) * MPH)], "speed": float(np.mean(tests.speeds)), "names": NAMES, "models": models}, indent=1) + "\n")
        print(f"saved {MODEL}")
    elif what == "check":
        check()
    elif what == "score":
        models, speed = load()
        now = {k: getattr(wheel, k) for k in SETTINGS}
        print("now    ", line(judge((now, models[:4], speed))))
        if rest:
            other = now | {k: float(v) for k, v in (word.split("=") for word in rest)}
            assert set(other) == set(SETTINGS), f"the settings are {', '.join(SETTINGS)}"
            print("changed", line(judge((other, models[:4], speed))))
    elif what == "search":
        models, speed = load()
        now = {k: getattr(wheel, k) for k in SETTINGS}
        rng, seconds = np.random.default_rng(0), float(rest[0]) if rest else 30
        with Pool() as pool:
            before, tried = judge((now, models[:4], speed)), []
            while time.time() - began < seconds:
                best = [s for _, s in sorted(((total(r), s) for r, s in tried), key=lambda x: x[0])[:8]]
                batch = []
                for n in range(4 * pool._processes):
                    if len(tried) < 300 or n % 4 == 0:
                        batch.append(now | {k: float(rng.uniform(*r)) for k, r in RANGES.items()})
                    else:   # near one of the best
                        base = best[rng.integers(len(best))]
                        batch.append(now | {k: float(np.clip(base[k] + rng.normal(0, 0.1) * (r[1] - r[0]), *r)) for k, r in RANGES.items()})
                tried += zip(pool.map(judge, [(s, models[:4], speed) for s in batch]), batch)
        print(f"tried {len(tried)}")
        print("now ", line(before))
        for result, settings in sorted(tried, key=lambda x: total(x[0]))[:5]:
            print("    ", line(result), "|", " ".join(f"{k}={v:.3g}" for k, v in settings.items()))
    else:
        sys.exit(__doc__)
