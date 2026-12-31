"""Send many different messages to the parked car and stop at the first one that the steering reacts to. Run on Gale: python scratch/probe_sweep.py known, or python scratch/probe_sweep.py unused [FIRST_ID in hex]

THIS SENDS TO THE CAR. Before running: engine on, in Park, parking brake on, foot on the brake, hands and arms off the wheel. Ctrl+C or turning the car off stops it.

- known, about 40 s: changed copies of messages that the brake computer probably sends (0x020, 0x1AA, 0x223, 0x0B4), each right after the real one. It tries steering amounts and single bits. The real speed stays in 0x0B4.
- unused, about 3 minutes: every ID below 0x700 that is in none of the logs, 8 at a time, with a steering amount of 500 in four different layouts. From 0x700 on are the diagnostic addresses, which can trigger real actions. SKIP holds the braking and cruise control messages of other Toyotas.

A reaction is a new power steering status (0x262), a wheel movement of more than 1.5 degrees, or three assist torque readings in a row above 150. It also stops if the car moves, leaves Park, goes quiet, shows a steering warning (0x394), or the engine speeds up by 600 rpm.
At the end it lists normally constant messages that changed, with what was being sent at that time.
Writes ~/lanecam/can_DATE_sweep.log in the format of canlog.py, with sent messages as TX and the ID.
"""
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent.parent / "live"))
import probe_request as car
from can_adapter import Adapter

SKIP = {0x283, 0x343, 0x344}
# These also change by themselves with the engine idling.
IDLE = set("024 025 0AA 0BA 1C4 1D0 224 260 262 263 2C1 2C3 361 380 38A 399 3A0 3BB 3BC 3D3 498 499 49A 49B 49C 49D 49F 4A7 4A8 4AC 4B0 4B1 4B2 4B3 614 615 619 61C 640".split())
AMOUNTS = [100, -100, 400, -400, 2000, -2000]
KNOWN_TIME = 0.15  # seconds per variant
UNUSED_TIME = 0.72  # seconds per group of 8 IDs
GROUP = 8


def put(body, offset, amount):
    return body[:offset] + amount.to_bytes(2, "big", signed=True) + body[offset + 2:]


def single_bits(length):
    return [(1 << bit).to_bytes(length, "big") for bit in range(length * 8)]


def known_variants():
    """(ID, body without the checksum). For 0x0B4, bytes 4-6 are filled in from the real message."""
    for flags in [0x07, 0x00, 0x01, 0x02, 0x04, 0x0F, 0x17, 0x27, 0x47, 0x87, 0xFF]:
        for amount in AMOUNTS:
            yield 0x020, put(bytes([0, 0, flags]), 0, amount)
    for msg_id, length in [(0x223, 7), (0x1AA, 5)]:
        for body in single_bits(length):
            yield msg_id, body
        for offset in range(length - 1):
            for amount in (400, -400):
                yield msg_id, put(bytes(length), offset, amount)
    for flags in single_bits(2):
        for amount in (400, -400):
            yield 0x0B4, put(flags + bytes(2), 2, amount)


def unused_layouts(msg_id):
    zeros = bytes(7)
    bodies = [put(zeros, 0, 500), put(b"\x81" + zeros[1:], 1, 500), put(b"\x80" + zeros[1:], 2, 500), put(b"\x81" + bytes(3), 1, 500)]
    return [car.with_checksum(msg_id, body) for body in bodies]


def watch(what, wait):
    """Read the car's messages. Returns them, and stops the script if something is wrong or the steering reacted."""
    global high_assist
    messages = car.receive(wait)
    for msg_id, data in messages:
        if msg_id not in IDLE and data not in constant.setdefault(msg_id, {data}):
            constant[msg_id].add(data)
            odd.append(f"{msg_id} {data.hex()} during {what}")
        if msg_id == "260":
            high_assist = high_assist + 1 if abs(car.signed(int.from_bytes(data[5:7], "big"), 16)) > 150 else 0
    car.check_car()
    assert rpm() < idle_rpm + 600, f"the engine sped up to {rpm():.0f} rpm during {what}"
    assert car.latest["262"][1] == status, f"REACTION: status 0x262 is {car.latest['262'][1].hex()} during {what}"
    assert abs(car.angle() - start_angle) <= 1.5, f"REACTION: the wheel turned from {start_angle} to {car.angle()} during {what}"
    assert high_assist < 3, f"REACTION: the motor pushed during {what}"
    return messages


def rpm():
    data = car.latest["1C4"][1]
    return car.signed(data[0] << 8 | data[1], 16) * 0.78125


def reopen():
    """Check that the messages so far got onto the bus, and continue."""
    adapter.close()
    errors = adapter.ask(b"E")
    assert errors.startswith(b"CANable Error Register: "), f"unexpected answer: {errors}"
    assert int(errors.split()[-1], 16) & 0x14 == 0, f"the messages did not get onto the bus: {errors}. Replug the adapter before trying again"
    adapter.open(listen_only=False)
    end = time.time() + 0.15
    while time.time() < end:
        car.receive(0.02)


def sweep_known():
    variants = list(known_variants())
    print(f"SENDING {len(variants)} variants", flush=True)
    for number, (msg_id, body) in enumerate(variants):
        if number % 40 == 0:
            reopen()
            print(f"  {number}/{len(variants)}, now 0x{msg_id:03X}", flush=True)
        name = f"{msg_id:03X}"
        end = time.time() + KNOWN_TIME
        second_copy = None
        while time.time() < end:
            for real_id, real in watch(f"{name} {body.hex()}", 0.001):
                if real_id == name:
                    data = car.with_checksum(msg_id, body + real[4:7] if msg_id == 0x0B4 else body)
                    car.send(name, data)
                    second_copy = time.time() + 0.004
            if second_copy and time.time() >= second_copy:
                car.send(name, data)
                second_copy = None


def unused_ids(first):
    used = {line.split()[1] for path in Path.home().glob("lanecam/can_*.log") for line in open(path) if len(line.split()) == 3}
    return [i for i in range(first, 0x700) if f"{i:03X}" not in used and i not in SKIP]


def sweep_unused(ids):
    print(f"SENDING on {len(ids)} unused IDs", flush=True)
    for number in range(0, len(ids), GROUP):
        group = ids[number:number + GROUP]
        if number % (GROUP * 12) == 0:
            reopen()
            print(f"  {number}/{len(ids)}, now 0x{group[0]:03X}", flush=True)
        messages = [(f"{i:03X}", data) for layout in zip(*[unused_layouts(i) for i in group]) for _ in range(18) for i, data in zip(group, layout)]
        start = time.time()
        for k, (name, data) in enumerate(messages):
            while (left := start + k * UNUSED_TIME / len(messages) - time.time()) > 0:
                watch(f"0x{group[0]:03X}-0x{group[-1]:03X}, layout {k * 4 // len(messages)}", left)
            car.send(name, data)


if __name__ == "__main__":
    mode = sys.argv[1]
    assert mode in ("known", "unused")
    ids = unused_ids(int(sys.argv[2], 16) if len(sys.argv) > 2 else 1)  # slow, so before the adapter opens: its buffer overflows if nobody reads it
    adapter = car.adapter = Adapter()
    path = Path.home() / f"lanecam/can_{time.strftime('%Y-%m-%d_%H-%M-%S')}_sweep.log"
    with open(path, "w") as log:
        car.log = log
        adapter.open(listen_only=True)
        constant, odd, high_assist = {}, [], 0
        end = time.time() + 5
        while time.time() < end:
            for msg_id, data in car.receive(0.05):
                constant.setdefault(msg_id, set()).add(data)
        car.check_car()
        start_angle, status, idle_rpm = car.angle(), car.latest["262"][1], rpm()
        try:
            if mode == "known":
                sweep_known()
            else:
                sweep_unused(ids)
            reopen()
            end = time.time() + 2
            while time.time() < end:
                watch("nothing, after the end", 0.05)
            print("finished: no reaction")
        finally:
            adapter.close()
            print("normally constant messages that changed:", *(odd or ["none"]), sep="\n  ")
            print(f"saved {path}", flush=True)
