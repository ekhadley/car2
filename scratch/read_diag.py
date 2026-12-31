"""Ask every computer in the parked car for its part number, software version, fault codes and live values. Run on Gale: python scratch/read_diag.py

THIS SENDS TO THE CAR, but only diagnostic requests that read (READ_SERVICES). It never clears codes, changes the session, unlocks, writes or controls anything.
Before running: ignition on, in Park. It stops if the car moves or goes quiet. Ctrl+C stops it at any time.
Requests go to an address such as 7A1 (power steering) and answers come back on that address + 8.
Writes ~/lanecam/diag_DATE.txt, one answer per line: address, request, answer, all in hex. The file holds the car's VIN.
"""
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent.parent / "live"))
from can_adapter import Adapter

READ_SERVICES = {0x01, 0x02, 0x03, 0x07, 0x09, 0x0A, 0x13, 0x18, 0x19, 0x1A, 0x21, 0x22, 0x3E}
NOT_SUPPORTED = 0x11
EPS, BRAKES, ENGINE, AIRBAG = 0x7A1, 0x7B0, 0x7E0, 0x780
IDENTITY = [bytes([0x1A, 0x88, i]) for i in range(3)] + [bytes([0x1A, i]) for i in range(0x80, 0xA0)] + [bytes([0x22, 0xF1, i]) for i in range(0x80, 0xA0)]
FAULTS = [bytes.fromhex(r) for r in ("13", "1380", "1381", "1382", "1800FF00", "1802FF00", "1901FF", "1902FF", "190A")]
LIVE = [bytes([0x21, i]) for i in range(256)]
OBD = [bytes([0x01, i]) for i in range(256)] + [bytes([0x02, 0x02, 0])] + [bytes([s]) for s in (0x03, 0x07, 0x0A)] + [bytes([0x09, i]) for i in range(16)]
EXTRA = [bytes([0x22, high, low]) for high in (0x00, 0x01, 0x10) for low in range(256)]
bus = {}  # ID: (time, data)


def receive(wait):
    """Read what arrived, keep the latest of each ID, stop if the car moves or goes quiet, and return the diagnostic answers."""
    answers = []
    for msg_id, data in adapter.read(wait):
        data = bytes.fromhex(data)
        bus[msg_id] = (time.time(), data)
        if len(msg_id) == 3 and int(msg_id, 16) >= 0x700:
            answers.append((int(msg_id, 16), data))
    when, speed = bus["0B4"] if "0B4" in bus else (0, None)
    assert time.time() - when < 0.5 or time.time() - started < 0.5, "no speed message from the car: is the ignition on?"
    assert speed is None or speed[5] == speed[6] == 0, "the car is moving"
    return answers


def transmit(address, payload):
    assert payload[0] == 0x30 or payload[1] in READ_SERVICES, f"not a read request: {payload.hex()}"
    adapter.send(f"{address:03X}", payload.ljust(8, b"\0"))


def ask(address, request, timeout=0.1):
    """Send one request and put together the answer, which can span several messages. None if there is no answer in time."""
    transmit(address, bytes([len(request)]) + request)
    answer, length = b"", None
    end = time.time() + timeout
    while time.time() < end:
        for msg_id, data in receive(end - time.time() if end > time.time() else 0):
            if msg_id != address + 8:
                continue
            kind = data[0] >> 4
            if kind == 0:
                message = data[1:1 + data[0]]
                if message[:1] == b"\x7f" and message[2:3] == b"\x78":  # "wait, still working on it"
                    end = time.time() + 2
                elif message[:1] == bytes([request[0] + 0x40]) or message[:2] == bytes([0x7F, request[0]]):
                    return message
            elif kind == 1:
                length, answer = (data[0] & 0x0F) << 8 | data[1], data[2:]
                transmit(address, bytes([0x30, 0, 2]))  # "send the rest, 2 ms apart"
                end = time.time() + 1
            elif kind == 2 and length:
                answer += data[1:]
                if len(answer) >= length:
                    return answer[:length]
    return None


def ask_all(address, requests):
    unsupported, silent, count = set(), {}, 0
    for request in requests:
        service = request[0]
        if service in unsupported or (service in (0x1A, 0x21, 0x22) and silent.get(service, 0) >= 8):
            continue
        answer = ask(address, request)
        if answer is None:
            silent[service] = silent.get(service, 0) + 1
        elif answer[0] == 0x7F:
            silent[service] = 0
            if answer[2:3] == bytes([NOT_SUPPORTED]):
                unsupported.add(service)
            log.write(f"{address:03X} {request.hex()} refused {answer.hex()}\n")
        else:
            silent[service] = 0
            count += 1
            log.write(f"{address:03X} {request.hex()} {answer.hex()}\n")
            if service != 0x01 and service != 0x21:
                text = "".join(chr(b) if 32 <= b < 127 else "." for b in answer)
                hidden = request[:2] in (b"\x09\x02", b"\x1a\x90") or request == b"\x22\xf1\x90"
                print(f"  {address:03X} {request.hex()}: {'(VIN, only in the file)' if hidden else answer.hex() + '  ' + text}", flush=True)
        log.flush()
    print(f"{address:03X}: {count} answers", flush=True)


def find_computers():
    """Send 'are you there' to every diagnostic address that the car doesn't use itself."""
    taken = {int(i, 16) for i in bus if len(i) == 3}
    found = set()
    for address in range(0x700, 0x7F8):
        if address in taken or 0x7E8 <= address <= 0x7EF or address == 0x7DF or address - 8 in found:
            continue
        transmit(address, b"\x02\x3e\x00")
        end = time.time() + 0.03
        while time.time() < end:
            found |= {msg_id - 8 for msg_id, data in receive(max(end - time.time(), 0)) if msg_id not in taken}
    return sorted(found)


adapter = Adapter()
path = Path.home() / f"lanecam/diag_{time.strftime('%Y-%m-%d_%H-%M-%S')}.txt"
adapter.open(listen_only=False)
started = time.time()
try:
    with open(path, "w") as log:
        while time.time() - started < 3:
            receive(0.1)
        assert "3BC" in bus and bus["3BC"][1][1] == 0x20, "not in Park"
        for address in (EPS, BRAKES):
            ask_all(address, IDENTITY + FAULTS + LIVE + EXTRA)
        computers = find_computers()
        print("computers that answer:", " ".join(f"{a:03X}" for a in computers), flush=True)
        ask_all(ENGINE, OBD)
        for address in computers:
            if address not in (EPS, BRAKES):
                ask_all(address, IDENTITY + FAULTS + ([] if address == AIRBAG else LIVE))
finally:
    adapter.close()
    print(f"took {time.time() - started:.0f} s, saved in {path}")
