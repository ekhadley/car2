"""Compare settings of wheel.py on the PARKED car, through drive.py, which has to be running: python scratch/swing_compare.py BRAKE=0 BRAKE=0.02 BRAKE=0.03,P=0.15

THIS MOVES THE STEERING WHEEL by up to about 25 degrees each way. Hands off. For each setting it goes to 15 degrees right for 3.5 s and then to 10 left for 4.5 s, and says how far it overshot and how much it still swung at the end.
"""
import sys
import time

from parked_moves import ask, state

s = state()
assert s["gear"] == "P" and s["speed"] == 0 and abs(s["hands"]) < 0.7 and not s["warning"] and not s["error"], [s[k] for k in ("gear", "speed", "hands", "warning", "error")]
try:
    ask(mode="pass")
    time.sleep(0.5)
    for setting in sys.argv[1:]:
        values = {k: float(v) for k, v in (pair.split("=") for pair in setting.split(","))}
        ask(wheel=values)
        text, off = "", []
        for target, seconds in ((-15, 3.5), (10, 4.5)):
            ask(mode="angle", angle=target)
            time.sleep(0.15)   # until the state shows the new mode
            rows, begin = [], time.monotonic()
            while (now := time.monotonic() - begin) < seconds:
                s = state()
                assert s["gear"] == "P" and not s["warning"] and not s["error"] and s["mode"] == "angle", [s[k] for k in ("gear", "warning", "error", "mode", "why", "angle")]
                rows.append((now, s["angle"], s["hands"]))
                time.sleep(0.03)
            aim = lambda t: max(target, begun - 20 * t) if target < begun else min(target, begun + 20 * t)   # the wanted angle moves at 20 degrees per second
            begun = rows[0][1]
            off += [abs(a - aim(t)) for t, a, _ in rows]
            angles, late = [a for _, a, _ in rows], [a for t, a, _ in rows if t > seconds - 1.5]
            sign = 1 if target > 0 else -1
            near = next((t for t, a, _ in rows if abs(a - target) < 1), None)
            text += f" | {target:+}: there after {'never' if near is None else f'{near:.1f} s'}, over by {max(0, max(a * sign for a in angles) - abs(target)):4.1f}, at the end {min(late):+6.1f} to {max(late):+6.1f}"
        print(f"{setting:34} off by {sum(off) / len(off):4.2f} on average, {max(off):4.1f} at most{text}", flush=True)
finally:
    ask(mode="pass")
