"""Turn the parked car's steering wheel to angles and hold it there, by adjusting the push that the ESP32 adds. Run on Gale, with hold.py running and pass-through on: python scratch/hold_angle.py ANGLE [ANGLE...]

THIS MOVES THE STEERING WHEEL. Before running: engine on, in Park, parking brake on. Angles are in degrees, positive is left, at most 15: parked tires need about 2 Nm for that, which is the most it may push.
It holds each angle for STAY seconds and then goes back to 0. It only listens on the bus.

It takes the push away and stops when the driver pushes by more than TAKEOVER, the wheel is past MAX_ANGLE, the car moves or leaves Park, a steering warning appears (0x394), or the bus goes quiet.
Writes ~/lanecam/angle_DATE.csv.
"""
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent.parent / "live"))
from can_adapter import Adapter

LEVELS = Path.home() / "lanecam/LEVELS"
STAY = 6  # seconds per angle
MAX_PUSH = 20  # steps, about 2 Nm
MAX_ANGLE = 45
TAKEOVER = 2.5  # Nm from the driver's hands
NM_PER_STEP = 0.098
NM_AT_REST = 0.0  # what the computer sees without any push
P = 0.5  # steps per degree
I = 1.2  # steps per degree and second
CLOSE = 0.7  # degrees. Inside this the push stays as it is, or the tires' grip would make it hunt back and forth
targets = [float(a) for a in sys.argv[1:]] + [0.0]
assert all(abs(t) <= 15 for t in targets), "angles must be within 15 degrees"

bus = {}


def signed(data):
    return int.from_bytes(data[:2], "big", signed=True)


def angle():
    d = bus["025"]
    steps = signed(d) & 0xFFF
    tenths = d[4] >> 4
    return (steps - 4096 if steps > 2047 else steps) * 1.5 + (tenths - 16 if tenths > 7 else tenths) * 0.1


def output(push):
    new = LEVELS.with_suffix(".new")
    new.write_text(f"p {push}")
    new.rename(LEVELS)


def listen(seconds):
    end = time.time() + seconds
    got = False
    while time.time() < end:
        for msg_id, data in adapter.read(max(end - time.time(), 0)):
            bus[msg_id] = bytes.fromhex(data)
            got = True
    assert got, "the bus went quiet"


assert LEVELS.read_text().strip() == "p 0", "pass-through is not on"
adapter = Adapter()
adapter.open(listen_only=True)
path = time.strftime(str(Path.home() / "lanecam/angle_%Y-%m-%d_%H-%M-%S.csv"))
pushes = []  # recent pushes, because the computer reports the total a little later
try:
    listen(1)
    assert bus["394"] == b"\0\0", "the steering has a fault"
    total = 0.0  # the slowly growing part of the push
    before = start = time.time()
    with open(path, "w") as f:
        f.write("t,target,angle,push,seen_nm,hands_nm,assist\n")
        while (now := time.time()) - start < STAY * len(targets):
            listen(0.02)
            target = targets[int((now - start) / STAY)]
            seen = signed(bus["260"][1:3]) / 100
            hands = min((seen - NM_AT_REST - p * NM_PER_STEP for p in pushes[-5:] or [0]), key=abs)
            f.write(f"{now - start:.3f},{target},{angle():.1f},{pushes[-1] if pushes else 0},{seen},{hands:.2f},{signed(bus['260'][5:7])}\n")
            assert bus["3BC"][1] == 0x20, "not in Park"
            assert bus["0B4"][5] == bus["0B4"][6] == 0, "the car is moving"
            assert bus["394"] == b"\0\0", f"steering warning: 0x394 is {bus['394'].hex()}"
            assert abs(angle()) < MAX_ANGLE, f"the wheel is at {angle():.1f}"
            assert abs(hands) < TAKEOVER, f"the driver took over with {hands:.1f} Nm"
            error = target - angle()
            if abs(error) > CLOSE:
                total = max(-MAX_PUSH, min(MAX_PUSH, total + I * error * (now - before)))
                push = round(max(-MAX_PUSH, min(MAX_PUSH, total + P * error)))
                pushes.append(push)
                output(push)
            before = now
finally:
    output(0)
    adapter.close()
    print(path)
print(f"finished at {angle():.1f} degrees")
