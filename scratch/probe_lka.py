"""Does the power steering computer react to the lane keeping message of newer RAV4s (0x2E4)? Run on Gale, parked: python scratch/probe_lka.py [PEAK]

THIS SENDS TO THE CAR. Without PEAK, the steering amount in every message is zero. With PEAK (at most 500, where newer RAV4s allow 1500), it really asks for steering.
Before running: engine on, in Park, parking brake on, wheel centered, hands and arms off the wheel. Ctrl+C stops it at any time.

1. Listens for 5 s and refuses to continue unless the engine runs, the car is in Park at speed 0, nobody else sends 0x2E4, and 0x262 is there.
2. Sends 0x2E4 for 5 s, 100 per second, with zero steering and the "please steer" bit off.
3. The same for 5 s with the "please steer" bit on, still with zero steering. Skipped if anything in step 2 looked like a warning.
   With PEAK, one part replaces steps 2 and 3: "please steer" on, 1 s of zero, then up to +PEAK, 1 s there, down to -PEAK, 1 s there, and back to zero, changing by 5 per message. It ends early if 0x262 changes.
4. Listens for 5 s, to see whether everything went back to how it was.

It stops sending at once if the speed is not 0, the car leaves Park, the wheel moves by more than 5 degrees, or the car's messages stop.
The result to look at is 0x262, the power steering computer's status, which was always 0000000069 in the logs of 2026-12-24.
Writes ~/lanecam/can_DATE_probe.log in the format of canlog.py, with the sent messages in it as 2E4.
"""
import sys
import time
from collections import defaultdict
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent.parent / "live"))
from can_adapter import Adapter

SECONDS = 5
PEAK = int(sys.argv[1]) if len(sys.argv) > 1 else 0
assert 0 <= PEAK <= 500 and PEAK % 5 == 0, "PEAK must be a multiple of 5 from 0 to 500"
ZERO = [0] * SECONDS * 100
UP_AND_DOWN = [0] * 100 + list(range(0, PEAK, 5)) + [PEAK] * 100 + list(range(PEAK, -PEAK, -5)) + [-PEAK] * 100 + list(range(-PEAK, 0, 5)) + [0] * 50
# These also change by themselves with the engine idling, going by the logs of 2026-12-24.
IDLE = set("024 025 0BA 1C4 1D0 224 260 263 2C1 2C3 361 380 38A 399 3A0 3BB 3BC 3D3 498 499 49A 49B 49C 49D 49F 4A7 4A8 4AC 4B0 4B1 4B2 4B3 614 61C 640".split())
latest = {}  # ID: (time, data)
seen = defaultdict(lambda: defaultdict(set))  # phase: ID: payloads


def lka_message(counter, request, steer):
    """Format from opendbc, STEERING_LKA. Bytes 1-2 are the steering amount, signed."""
    body = bytes([0x80 | (counter % 64) << 1 | request, *steer.to_bytes(2, "big", signed=True), 0])
    return body + bytes([(0x02 + 0xE4 + 5 + sum(body)) & 0xFF])


def signed(value, bits):
    return value - (1 << bits) if value >> (bits - 1) else value


def angle():
    data = latest["025"][1]
    return signed((data[0] & 0x0F) << 8 | data[1], 12) * 1.5


def check_parked():
    now = time.time()
    for msg_id, name, max_age in [("0B4", "speed", 0.3), ("025", "steering angle", 0.3), ("262", "power steering status", 0.3), ("1C4", "engine speed", 0.3), ("3BC", "gear", 2.5)]:
        assert msg_id in latest and now - latest[msg_id][0] < max_age, f"no {name} message (0x{msg_id}) from the car"
    speed, gear, rpm = latest["0B4"][1], latest["3BC"][1], latest["1C4"][1]
    assert speed[5] == speed[6] == 0, "the car is moving"
    assert gear[1] == 0x20, "not in Park"
    assert signed(rpm[0] << 8 | rpm[1], 16) * 0.78125 > 400, "the engine is not running"


def receive(phase, wait):
    messages = adapter.read(wait)
    now = time.time()
    for msg_id, data in messages:
        log.write(f"{now:.4f} {msg_id} {data}\n")
        latest[msg_id] = (now, bytes.fromhex(data))
        seen[phase][msg_id].add(data)


def listen(phase):
    print(f"{phase}: listening for {SECONDS} s", flush=True)
    adapter.open(listen_only=True)
    end = time.time() + SECONDS
    while time.time() < end:
        receive(phase, 0.1)
    adapter.close()
    check_parked()


def send(phase, request, amounts):
    print(f"{phase}: SENDING steering from {min(amounts)} to {max(amounts)} for {len(amounts) / 100:.0f} s", flush=True)
    start_angle = angle()
    adapter.open(listen_only=False)
    try:
        start = time.time()
        while time.time() - start < 0.2:
            receive(phase, 0.05)
        check_parked()
        start = time.time()
        for counter, steer in enumerate(amounts):
            data = lka_message(counter, request, steer)
            adapter.send("2E4", data)
            log.write(f"{time.time():.4f} 2E4 {data.hex().upper()}\n")
            while (left := start + (counter + 1) / 100 - time.time()) > 0:
                receive(phase, left)
            check_parked()
            assert abs(angle() - start_angle) <= 5, "the wheel moved by more than 5 degrees"
            if PEAK and "262" in changed(phase):
                print(f"0x262 changed at steering amount {steer}, so sending stops here", flush=True)
                break
    finally:
        adapter.close()
    errors = adapter.ask(b"E")
    assert errors.startswith(b"CANable Error Register: "), f"unexpected answer: {errors}"
    assert int(errors.split()[-1], 16) & 0x14 == 0, f"the messages did not get onto the bus: {errors}. Replug the adapter before trying again"


def changed(phase):
    """Messages that normally stay constant at idle, but were different in this phase than while listening before."""
    return {msg_id: seen[phase][msg_id] - payloads for msg_id, payloads in seen["before"].items() if msg_id not in IDLE and seen[phase][msg_id] - payloads}


adapter = Adapter()
path = Path.home() / f"lanecam/can_{time.strftime('%Y-%m-%d_%H-%M-%S')}_probe.log"
with open(path, "w") as log:
    listen("before")
    assert "2E4" not in latest, "something in the car already sends 0x2E4"
    if PEAK:
        send("request steering", 1, UP_AND_DOWN)
    else:
        send("request off", 0, ZERO)
        if "394" in changed("request off"):
            print("skipping the second part: 0x394, probably the power steering warning light, changed", flush=True)
        else:
            send("request on", 1, ZERO)
    listen("after")

print(f"\nPower steering status, 0x262 (saved in {path}):")
for phase, messages in seen.items():
    print(f"  {phase:12s} {', '.join(sorted(messages['262']))}")
for phase, messages in seen.items():
    assist = [signed(int(data[10:14], 16), 16) for data in messages["260"]]
    print(f"Assist torque in '{phase}': {min(assist)} to {max(assist)}")
for phase in list(seen)[1:]:
    others = {msg_id: sorted(payloads)[:3] for msg_id, payloads in changed(phase).items() if msg_id != "262"}
    print(f"Other normally constant messages that changed in '{phase}': {others or 'none'}")
reacted = any("262" in changed(phase) for phase in seen if phase.startswith("request"))
print("\nIT REACTED: the power steering computer's status changed while we were sending." if reacted else "\nNo reaction in the power steering computer's status.")
