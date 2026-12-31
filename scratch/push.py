"""Push the steering of the parked car through the torque sensor wires, while hold.py keeps the ESP32 running. Run on Gale: python scratch/push.py PEAK [HOLD_SECONDS]

THIS MOVES THE STEERING WHEEL. Before running: engine on, in Park, parking brake on, hands and arms out of the wheel. Ctrl+C stops it.
Pass-through has to be on (passthrough.py). PEAK is the push that the ESP adds to the driver's, in steps of 12 mV on each wire, from -20 to 20. The sign is the direction. About 10 steps should look like 1 Nm.
It holds 0 for 2 s, goes to PEAK at 5 steps per second, holds for HOLD_SECONDS (default 2), and goes back to 0.

It takes the added push away within 0.6 s if the wheel turns by more than MAX_TURN degrees, the car moves or leaves Park, a steering warning appears (0x394), or the car stops answering. The driver's push still passes through.
It also SENDS diagnostic requests that only read (2121, 2122, 2115, 2107).
Writes ~/lanecam/push_DATE.csv.
"""
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent.parent / "live"))
from can_adapter import Adapter

LEVELS = Path.home() / "lanecam/LEVELS"  # hold.py follows this file
SPEED = 5  # steps per second
MAX_TURN = 30  # degrees
VOLTS = 4.9725 / 255
PEAK = int(sys.argv[1])
HOLD = float(sys.argv[2]) if len(sys.argv) > 2 else 2
assert -20 <= PEAK <= 20, "PEAK must be from -20 to 20, about 2 Nm"

bus = {}  # ID: latest data


def signed(data):
    return int.from_bytes(data[:2], "big", signed=True)


def read(seconds, wanted=None):
    """Keep the latest data of each ID. Return the answer to diagnostic request 21 `wanted` as soon as it comes."""
    end = time.time() + seconds
    while time.time() < end:
        found = None
        for msg_id, data in adapter.read(max(end - time.time(), 0)):
            data = bytes.fromhex(data)
            bus[msg_id] = data
            if msg_id == "7A9" and wanted and data[1:3] == bytes([0x61, wanted]):
                found = data[3:1 + data[0]]
        if found:
            return found
    assert wanted is None, f"no answer to 21{wanted:02X}"


def ask(request):
    adapter.send("7A1", bytes([2, 0x21, request]).ljust(8, b"\0"))
    return read(0.1, request)


def angle():
    d = bus["025"]
    steps = signed(d) & 0xFFF
    tenths = d[4] >> 4
    return (steps - 4096 if steps > 2047 else steps) * 1.5 + (tenths - 16 if tenths > 7 else tenths) * 0.1


def output(shift):
    new = LEVELS.with_suffix(".new")
    new.write_text(f"p {shift}")
    new.rename(LEVELS)


def plan(t):
    """The shift at t seconds, or None at the end."""
    ramp = abs(PEAK) / SPEED
    for length, start, end in ((2, 0, 0), (ramp, 0, PEAK), (HOLD, PEAK, PEAK), (ramp, PEAK, 0), (1, 0, 0)):
        if t < length:
            return round(start + (end - start) * t / length)
        t -= length


assert LEVELS.read_text().strip() == "p 0", "pass-through is not on"

adapter = Adapter()
adapter.open(listen_only=False)
path = time.strftime("/home/ek/lanecam/push_%Y-%m-%d_%H-%M-%S.csv")
try:
    read(2)
    assert signed(bus["1C4"]) > 0, "the engine is off"
    assert bus["394"] == b"\0\0", "the steering has a fault"
    first_angle, first_status = angle(), bus["394"]
    start = time.time()
    with open(path, "w") as f:
        f.write("t,shift,v21,v22,torque_nm,current_2107,assist,angle,status394\n")
        while (shift := plan(time.time() - start)) is not None:
            assert bus["3BC"][1] == 0x20, "not in Park"
            assert bus["0B4"][5] == bus["0B4"][6] == 0, "the car is moving"
            assert bus["394"] == first_status, f"steering warning: 0x394 is {bus['394'].hex()}"
            assert abs(angle() - first_angle) < MAX_TURN, f"the wheel turned from {first_angle:.1f} to {angle():.1f}"
            output(shift)
            v21, v22, torque, current = (ask(r) for r in (0x21, 0x22, 0x15, 0x07))
            f.write(f"{time.time() - start:.3f},{shift},{v21[0] * VOLTS:.4f},{v22[0] * VOLTS:.4f},{signed(torque) / 100},{signed(current)},{signed(bus['260'][5:7])},{angle():.1f},{bus['394'].hex()}\n")
finally:
    output(0)
    adapter.close()
    print(path)
print(f"finished, the wheel went from {first_angle:.1f} to {angle():.1f} degrees")
