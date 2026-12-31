"""Move the wheel of the PARKED car through drive.py, which has to be running: python scratch/parked_moves.py push 1 -1    or    angle 5 -5 0

THIS MOVES THE STEERING WHEEL. Hands off. Each value (Nm or degrees, left is positive) is held for HOLD seconds. After each push it goes back to pass-through for REST seconds.
It goes back to pass-through at the end, and at once when the car leaves Park, reports a steering fault, or the wheel turned more than MOST degrees from where it started. drive.py logs everything.
"""
import json
import os
import sys
import time
import urllib.request

ADDRESS = os.environ.get("DRIVE", "http://localhost:7441")
HOLD, REST, MOST = 4, 2, 40


def state():
    return json.loads(urllib.request.urlopen(ADDRESS + "/state", timeout=2).read())


def ask(**what):
    urllib.request.urlopen(urllib.request.Request(ADDRESS + "/set", json.dumps(what).encode(), {"Content-Type": "application/json"}), timeout=2)


def watch(seconds):
    rows, end = [], time.monotonic() + seconds
    while time.monotonic() < end:
        s = state()
        assert s["gear"] == "P" and not s["warning"] and not s["error"] and abs(s["angle"] - start) < MOST and s["mode"] == mode, f"stopped: {s['gear']=} {s['warning']=} {s['error']=} {s['angle']=} {s['mode']=} {s['why']}"
        rows.append(s)
        time.sleep(0.05)
    return rows


if __name__ == "__main__":
    kind, values = sys.argv[1], [float(v) for v in sys.argv[2:]]
    assert kind in ("push", "angle") and values
    first = state()
    assert first["mode"] == "pass" and first["gear"] == "P" and first["speed"] == 0 and abs(first["hands"]) < 0.7, f"needs pass-through, Park and hands off: {first['mode']}, {first['gear']}, {first['hands']} Nm"
    start = first["angle"]
    try:
        for value in values:
            mode = kind
            ask(mode=kind, **{kind: value})
            time.sleep(0.1)
            rows = watch(HOLD)
            last = rows[-20:]
            mean = lambda key: sum(r[key] for r in last) / len(last)
            hit = next((i * HOLD / len(rows) for i, r in enumerate(rows) if kind == "angle" and abs(r["angle"] - value) < 1), None)
            print(f"{kind} {value:+g}: angle {rows[0]['angle']:+.1f} -> {mean('angle'):+.1f} (from {min(r['angle'] for r in rows):+.1f} to {max(r['angle'] for r in rows):+.1f}), push {mean('push'):+.2f}, car sees {mean('seen'):+.2f} Nm, hands {mean('hands'):+.2f}" + (f", within 1 degree after {hit:.1f} s" if hit is not None else ""), flush=True)
            if kind == "push":
                mode = "pass"
                ask(mode="pass")
                time.sleep(0.1)
                print(f"    let go: back at {watch(REST)[-1]['angle']:+.1f}", flush=True)
    finally:
        ask(mode="pass")
    time.sleep(0.3)
    s = state()
    print("now", {k: s[k] for k in ("mode", "esp", "angle", "push", "warning", "lost", "garbled", "why")})
