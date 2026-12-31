"""Make the ESP's program fail in the PARKED car, through drive.py, which has to be running: python scratch/parked_failures.py crash:0 hang:0 crash:2 hang:2

THIS MOVES THE STEERING WHEEL when the number, a push in Nm, isn't 0. Hands off for those.
Each one: pass-through, the push for 3 s, then the failure. It then checks that the ESP came back with its relays off and that the car reports no steering fault for WATCH seconds. drive.py logs everything, 50 times a second, and every message from the car.
"""
import sys
import time

from parked_moves import ask, state

WATCH = 5


def until(wanted, seconds):
    start = time.monotonic()
    while time.monotonic() - start < seconds:
        s = state()
        if wanted(s):
            return s, time.monotonic() - start
        time.sleep(0.02)
    raise AssertionError(f"waited {seconds} s: {[s[k] for k in ('mode', 'state', 'why', 'esp', 'angle', 'hands', 'warning', 'error')]}")


for test in sys.argv[1:]:
    kind, push = test.split(":")
    s = state()
    assert s["gear"] == "P" and s["speed"] == 0 and not s["warning"] and not s["error"], s
    ask(mode="pass")
    until(lambda s: s["esp"] == "pass", 2)
    time.sleep(1)
    if float(push):
        ask(mode="push", push=float(push))
        time.sleep(3)
    before = state()
    ask(**{"break": kind})
    after, took = until(lambda s: s["esp"] == "off" and s["mode"] == "off", 3)
    rows, end = [], time.monotonic() + WATCH
    while time.monotonic() < end:
        rows.append(state())
        time.sleep(0.03)
    fault = any(r["warning"] for r in rows)
    print(f"{kind} at {push} Nm: angle {before['angle']:+.1f} -> {rows[-1]['angle']:+.1f} (from {min(r['angle'] for r in rows):+.1f} to {max(r['angle'] for r in rows):+.1f}), relays off as seen after {took:.2f} s, car saw {min(r['seen'] for r in rows):+.2f} to {max(r['seen'] for r in rows):+.2f} Nm, fault: {fault}, {after['why']}", flush=True)
    assert not fault, "the car reports a steering fault"
