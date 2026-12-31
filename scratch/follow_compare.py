"""What driving asks of the wheel, on the PARKED car, through drive.py, which has to be running: python scratch/follow_compare.py KP=0.3 KP=0.2,KD=0.03

THIS MOVES THE STEERING WHEEL, up to about 35 degrees. Hands off. About 25 s for each setting:
- small corrections: 2 to the left, 2 to the right, and back
- following a wanted angle that moves back and forth by 5 degrees in 4 s
- a knock: a push of 2.6 Nm for 0.5 s, and then back to 0 degrees
"""
import math
import sys
import time

from parked_moves import ask, state


def watch(seconds, target):
    """Angles over that time. target(t) is asked for all along."""
    rows, begin = [], time.monotonic()
    while (t := time.monotonic() - begin) < seconds:
        ask(angle=round(target(t), 2))
        s = state()
        assert s["gear"] == "P" and not s["warning"] and not s["error"] and s["mode"] == "angle", [s[k] for k in ("gear", "warning", "error", "mode", "why", "angle")]
        rows.append((t, target(t), s["angle"]))
        time.sleep(0.03)
    return rows


s = state()
assert s["gear"] == "P" and s["speed"] == 0 and abs(s["hands"]) < 0.7 and not s["warning"] and not s["error"], [s[k] for k in ("gear", "speed", "hands", "warning", "error")]
try:
    for setting in sys.argv[1:]:
        ask(wheel={k: float(v) for k, v in (pair.split("=") for pair in setting.split(","))})
        ask(mode="angle", angle=0)
        time.sleep(0.15)
        watch(3, lambda t: 0)
        text = "small: "
        for target in (2, -2, 0):
            rows = watch(2, lambda t: target)
            text += f"{target:+} -> {rows[-1][2]:+.1f} "
        rows = [r for r in watch(9, lambda t: 5 * math.sin(math.pi * t / 2)) if r[0] > 1]
        late = min((sum(abs(b[2] - a[1]) for a, b in zip(rows, rows[k:])) / (len(rows) - k), k) for k in range(20))
        text += f"| following: off by {sum(abs(a - w) for _, w, a in rows) / len(rows):.2f}, at most {max(abs(a - w) for _, w, a in rows):.1f}, late by {late[1] * rows[-1][0] / len(rows):.2f} s | knock: "
        ask(mode="push", push=0)
        time.sleep(1.1)
        ask(push=2.6)
        time.sleep(0.5)
        ask(mode="angle", angle=0)
        time.sleep(0.15)
        rows = watch(4, lambda t: 0)
        back = next((t for i, (t, _, a) in enumerate(rows) if all(abs(b) < 1.5 for _, _, b in rows[i:])), None)
        text += f"from {max(rows, key=lambda r: abs(r[2]))[2]:+.0f}, within 1.5 for good after {'never' if back is None else f'{back:.1f} s'}, other side {min(a for _, _, a in rows):+.1f}, end {rows[-1][2]:+.1f}"
        print(f"{setting:22} {text}", flush=True)
finally:
    ask(mode="pass")
