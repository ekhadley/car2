"""Read the power steering computer's fault codes and live torque values in the parked car. Run on Gale: python scratch/eps_check.py [WATCH_SECONDS]

It first listens for 3 seconds and stops unless the car is in Park and still. Then it SENDS diagnostic requests that only read: fault codes (13, 18) and live values (21). With WATCH_SECONDS it then prints driver torque and assist torque from the bus for that long, sending nothing.
"""
import sys
import time

from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent.parent / "live"))
from can_adapter import Adapter

EPS = 0x7A1
FAULTS = ["13", "1380", "1381", "1382", "1800FF00", "1802FF00"]
LIVE = ["2107", "2108", "2115", "2119", "211A", "211B", "211C"]
bus = {}


def listen(seconds):
    """Keep the latest data of each ID, and return the power steering computer's diagnostic messages."""
    answers = []
    end = time.time() + seconds
    while time.time() < end:
        for msg_id, data in adapter.read(max(end - time.time(), 0)):
            data = bytes.fromhex(data)
            bus[msg_id] = data
            if msg_id == f"{EPS + 8:03X}":
                answers.append(data)
    return answers


def ask(request):
    request = bytes.fromhex(request)
    assert request[0] in (0x13, 0x18, 0x21), "not a read request"
    adapter.send(f"{EPS:03X}", (bytes([len(request)]) + request).ljust(8, b"\0"))
    first = listen(0.3)
    if first and first[0][0] >> 4 == 1:  # a long answer: ask for the rest
        adapter.send(f"{EPS:03X}", bytes([0x30, 0, 2]).ljust(8, b"\0"))
        length = (first[0][0] & 0x0F) << 8 | first[0][1]
        return (first[0][2:] + b"".join(d[1:] for d in listen(0.5)))[:length].hex()
    return " / ".join(d[1:1 + d[0]].hex() for d in first) or "no answer"


def signed(high, low):
    return int.from_bytes(bytes([high, low]), "big", signed=True)


def torques():
    d = bus["260"]
    return f"driver torque {signed(d[1], d[2])}, assist torque {signed(d[5], d[6])}, 0x260 {d.hex()}"


adapter = Adapter()
adapter.open(listen_only=True)
listen(3)
print(f"{len(bus)} IDs on the bus")
for msg_id in ("260", "262", "394", "025", "1C4", "3BC", "0B4"):
    print(f"  0x{msg_id}: {bus[msg_id].hex() if msg_id in bus else 'MISSING'}")
if "260" in bus:
    print(" ", torques())
assert bus["3BC"][1] == 0x20, "not in Park"
assert bus["0B4"][5] == bus["0B4"][6] == 0, "the car is moving"
adapter.close()

adapter.open(listen_only=False)
for request in FAULTS + LIVE:
    print(f"  {request}: {ask(request)}")
adapter.close()

adapter.open(listen_only=True)
end = time.time() + (float(sys.argv[1]) if len(sys.argv) > 1 else 0)
while time.time() < end:
    listen(0.5)
    print(" ", torques(), flush=True)
adapter.close()
