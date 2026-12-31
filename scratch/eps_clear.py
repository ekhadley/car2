"""Clear the power steering computer's stored fault codes in the parked car. Run on Gale: python scratch/eps_clear.py

It SENDS the "clear fault codes" request. Before and after, it reads the fault codes, both torque sensor voltages (2121, 2122) and the steering warning (0x394).
"""
import sys
import time

from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent.parent / "live"))
from can_adapter import Adapter

CLEAR = "14"  # answered with 54. It rejects 14FF00
bus = {}


def ask(request, seconds=0.5):
    """The answer's data in hex, waiting on while the computer says that it is busy (7F xx 78)."""
    request = bytes.fromhex(request)
    adapter.send("7A1", (bytes([len(request)]) + request).ljust(8, b"\0"))
    end = time.time() + seconds
    while time.time() < end:
        for msg_id, data in adapter.read(max(end - time.time(), 0)):
            data = bytes.fromhex(data)
            bus[msg_id] = data
            if msg_id == "7A9":
                answer = data[1:1 + data[0]]
                if answer[0] == 0x7F and answer[2] == 0x78:
                    end = time.time() + 5
                    continue
                return answer.hex()
    return "no answer"


def listen(seconds):
    end = time.time() + seconds
    while time.time() < end:
        for msg_id, data in adapter.read(0.1):
            bus[msg_id] = bytes.fromhex(data)


def show():
    print("   ", *(f"{r}: {ask(r)}," for r in ("1380", "1381", "1382", "2121", "2122")), f"0x394: {bus['394'].hex()}", flush=True)


adapter = Adapter()
adapter.open(listen_only=False)
listen(2)
assert bus["3BC"][1] == 0x20, "not in Park"
assert bus["0B4"][5] == bus["0B4"][6] == 0, "the car is moving"
show()
answer = ask(CLEAR)
assert answer == "54", answer
print("  cleared")
for _ in range(5):
    show()
    listen(1.5)
adapter.close()
