"""Does the steering motor react to a possible steering request, in Park? Run on Gale: python scratch/probe_request.py [STAGE...], with names from STAGES. Without a name it runs all of them, about 40 s.

THIS SENDS TO THE CAR. Before running: engine on, in Park, parking brake on, hands and arms off the wheel. Ctrl+C stops it at any time.
Each stage asks for steering one way for 1 s and then the other way, with a ramp in between, and then listens for 1.5 s.

- speed-*: copies of the car's own speed message, 0x0B4, with a steering amount in bytes 2-3, which are zero except during ABS stops, where they reached -420. The real speed stays in. Each copy goes out right after the real message, so that the two are never on the bus at the same moment. `x4` sends four copies for each real one. `abs` also sends 0x223 the way the brake computer does during ABS.
- lka-*: the lane keeping message of newer RAV4s, 0x2E4, together with the camera message 0x48B.

It stops everything at the first reaction, and also if the car moves, leaves Park, goes quiet, shows a steering warning (0x394), or the wheel turns by more than 5 degrees.
Writes ~/lanecam/can_DATE_request.log in the format of canlog.py, with sent messages as TX and the ID.
"""
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent.parent / "live"))
from can_adapter import Adapter

STAGES = {  # name: (kind, peak amount, copies per real message, ABS flags)
    "speed-x1": ("speed", 400, 1, False),
    "speed-x4": ("speed", 400, 4, False),
    "speed-abs-x1": ("speed", 400, 1, True),
    "speed-abs-x4": ("speed", 400, 4, True),
    "lka-500": ("lka", 500, 0, False),
    "lka-1500": ("lka", 1500, 0, False),
}
LENGTH = 5  # seconds of sending per stage
COPY_GAP = 0.005  # the real message comes every 24 ms, so four copies end well before the next one
latest = {}  # ID: (time, data)


def signed(value, bits):
    return value - (1 << bits) if value >> (bits - 1) else value


def with_checksum(msg_id, body):
    return body + bytes([((msg_id >> 8) + (msg_id & 0xFF) + len(body) + 1 + sum(body)) & 0xFF])


def amount_at(t, peak):
    """0 to peak in 1 s, 1 s there, to -peak in 1 s, 1 s there, back to 0 in 1 s."""
    points = [(0, 0), (1, peak), (2, peak), (3, -peak), (4, -peak), (5, 0)]
    for (t0, a0), (t1, a1) in zip(points, points[1:]):
        if t <= t1:
            return round(a0 + (a1 - a0) * (t - t0) / (t1 - t0))
    return 0


def angle():
    data = latest["025"][1]
    return signed((data[0] & 0x0F) << 8 | data[1], 12) * 1.5


def check_car():
    now = time.time()
    for msg_id, name, max_age in [("0B4", "speed", 0.3), ("025", "steering angle", 0.3), ("262", "power steering status", 0.3), ("1C4", "engine speed", 0.3), ("3BC", "gear", 2.5)]:
        assert msg_id in latest and now - latest[msg_id][0] < max_age, f"no {name} message (0x{msg_id}) from the car"
    speed, gear, rpm = latest["0B4"][1], latest["3BC"][1], latest["1C4"][1]
    assert speed[5] == speed[6] == 0, "the car is moving"
    assert gear[1] == 0x20, "not in Park"
    assert signed(rpm[0] << 8 | rpm[1], 16) * 0.78125 > 400, "the engine is not running"
    assert "394" not in latest or latest["394"][1] == b"\0\0", f"steering warning, 0x394 is {latest['394'][1].hex()}"


def receive(wait):
    messages = [(msg_id, bytes.fromhex(data)) for msg_id, data in adapter.read(wait)]
    now = time.time()
    for msg_id, data in messages:
        log.write(f"{now:.4f} {msg_id} {data.hex().upper()}\n")
        latest[msg_id] = (now, data)
    return messages


def send(msg_id, data):
    adapter.send(msg_id, data)
    log.write(f"{time.time():.4f} TX{msg_id} {data.hex().upper()}\n")


def listen(seconds):
    """Returns the average assist torque."""
    adapter.open(listen_only=True)
    assist = []
    end = time.time() + seconds
    while time.time() < end:
        assist += [signed(int.from_bytes(data[5:7], "big"), 16) for msg_id, data in receive(0.05) if msg_id == "260"]
    adapter.close()
    check_car()
    return sum(assist) / len(assist)


def run(name):
    """Send one stage. Returns True if the steering reacted."""
    kind, peak, copies, abs_flags = STAGES[name]
    rest = listen(1.5)
    start_angle, status = angle(), latest["262"][1]
    print(f"{name}: SENDING up to {peak} each way", flush=True)
    held = {1: [], -1: []}  # assist torque while the amount is held, by direction
    angles, statuses, sent = [], set(), 0
    due = []  # speed: (time, ID, body without the amount)
    adapter.open(listen_only=False)
    try:
        while not receive(0.05):
            pass
        start = next_lka = next_camera = time.time()
        counter = 0
        while (t := time.time() - start) < LENGTH:
            amount = amount_at(t, peak)
            for msg_id, data in receive(0.001):
                if msg_id == "0B4" and kind == "speed":
                    due = [(time.time() + i * COPY_GAP, data) for i in range(copies)]
                elif msg_id == "223" and abs_flags:
                    send("223", with_checksum(0x223, bytes([0x10, 0, 0, 0, 0, 0x10, 0])))
                elif msg_id == "260" and abs(amount) == peak:
                    held[1 if amount > 0 else -1].append(signed(int.from_bytes(data[5:7], "big"), 16))
                elif msg_id == "025":
                    angles.append(angle())
                elif msg_id == "262":
                    statuses.add(data)
            now = time.time()
            while due and due[0][0] <= now:
                data = due.pop(0)[1]
                send("0B4", with_checksum(0x0B4, data[:2] + amount.to_bytes(2, "big", signed=True) + data[4:7]))
                sent += 1
            if kind == "lka" and now >= next_lka:
                next_lka += 0.01
                send("2E4", with_checksum(0x2E4, bytes([0x80 | (counter % 64) << 1 | 1, *amount.to_bytes(2, "big", signed=True), 0])))
                counter += 1
                sent += 1
            if kind == "lka" and now >= next_camera:
                next_camera += 0.025
                send("48B", bytes.fromhex("6606080A02000000"))
            check_car()
            assert abs(angle() - start_angle) <= 5, f"THE WHEEL TURNED from {start_angle} to {angle()} degrees, at amount {amount}"
    finally:
        adapter.close()
    errors = adapter.ask(b"E")
    assert errors.startswith(b"CANable Error Register: "), f"unexpected answer: {errors}"
    assert int(errors.split()[-1], 16) & 0x14 == 0, f"the messages did not get onto the bus: {errors}. Replug the adapter before trying again"
    plus, minus = (sum(held[side]) / len(held[side]) for side in (1, -1))
    print(f"  sent {sent} | assist torque: {rest:.0f} at rest, {plus:.0f} at +{peak}, {minus:.0f} at -{peak} | wheel {min(angles)} to {max(angles)} degrees | status {', '.join(s.hex() for s in statuses)}", flush=True)
    return statuses != {status} or max(angles) - min(angles) > 1.5 or abs(plus - rest) > 100 or abs(minus - rest) > 100


if __name__ == "__main__":
    names = sys.argv[1:] or list(STAGES)
    adapter = Adapter()
    path = Path.home() / f"lanecam/can_{time.strftime('%Y-%m-%d_%H-%M-%S')}_request.log"
    with open(path, "w") as log:
        listen(3)
        assert "2E4" not in latest and "48B" not in latest, "something in the car already sends lane keeping messages"
        for name in names:
            if run(name):
                print(f"REACTION in {name}, so sending stops here", flush=True)
                break
        else:
            print("no reaction in any stage")
        print(f"assist torque afterwards: {listen(1.5):.0f}")
    print(f"saved {path}")
