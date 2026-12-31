"""Log the car's bus and the torque sensor's signals during a drive, on Gale, without a network: python scratch/drive_log.py. It runs until it is stopped, and reconnects by itself when a cable drops or the ignition goes off and on.

It never sends on the bus and never switches the relays on, so the steering stays stock. The ESP32 runs its own program for this, and its installed one comes back at the next power-up.
Writes to ~/lanecam:
- can_DATE_drivelog.log, in the format of canlog.py: unix time, ID, data.
- esp_DATE_drivelog.csv: unix time, then "level" with the lowest and highest green and red in mV at the ESP32's pins for every 10 ms, or "wave" with microseconds, green and red. A jump of over 200 mV between two readings saves about 100 ms of waves, and for about half a second after it no levels come.
- events_DATE_drivelog.txt: faults, sudden jumps of the torque reading, waves, and lost connections.
"""
import termios
import threading
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent.parent / "live"))
import wiggle
from can_adapter import Adapter

wiggle.ESP_CODE = r'''
import gc, time
from array import array
from machine import ADC, Pin, mem32
gc.enable()
relays = Pin(23, Pin.OUT, value=0)
for reg in (0x3FF48484, 0x3FF48488):
    mem32[reg] = 0
green, red = ADC(Pin(34), atten=ADC.ATTN_11DB), ADC(Pin(35), atten=ADC.ATTN_11DB)
N, AFTER = 400, 280
G, R, T = array("h", [0] * N), array("h", [0] * N), array("i", [0] * N)

def run(left):
    k, gb, rb = 0, green.read_uv() // 1000, red.read_uv() // 1000
    while True:
        gl = rl = 9999
        gh = rh = 0
        end = time.ticks_add(time.ticks_us(), 10000)
        while time.ticks_diff(end, time.ticks_us()) > 0:
            g = green.read_uv() // 1000
            r = red.read_uv() // 1000
            G[k] = g; R[k] = r; T[k] = time.ticks_us()
            k = (k + 1) % N
            if g < gl: gl = g
            if g > gh: gh = g
            if r < rl: rl = r
            if r > rh: rh = r
            if left:
                left -= 1
                if left == 0:
                    t0 = T[k]
                    for j in range(N):
                        i = (k + j) % N
                        print("d", time.ticks_diff(T[i], t0), G[i], R[i])
                    gc.collect()
                    print("e")
                    break
            elif abs(g - gb) > 200 or abs(r - rb) > 200:
                left = AFTER
            gb = g; rb = r
        print("c", gl, gh, rl, rh)
        gc.collect()
run(N)
'''
FOLDER = Path.home() / "lanecam"
DATE = time.strftime("%Y-%m-%d_%H-%M-%S")
events = open(FOLDER / f"events_{DATE}_drivelog.txt", "w", buffering=1)


def event(text):
    line = f"{time.time():.3f} {time.strftime('%H:%M:%S')} {text}"
    print(line, flush=True)
    events.write(line + "\n")


def log_bus(file):
    adapter = Adapter()
    adapter.open(listen_only=True)
    event("bus: connected")
    status, torque, quiet, flushed = None, 0, False, time.time()
    while True:
        messages = adapter.read(1)
        now = time.time()
        if quiet != (not messages):
            quiet = not messages
            event("bus: quiet" if quiet else "bus: messages")
        for msg_id, data in messages:
            file.write(f"{now:.4f} {msg_id} {data}\n")
            if msg_id == "394" and data != status:
                status = data
                event(f"steering status {status}")
            elif msg_id == "260":
                before, torque = torque, int.from_bytes(bytes.fromhex(data)[1:3], "big", signed=True) / 100
                if abs(torque - before) > 3:
                    event(f"torque reading jumped from {before} to {torque} Nm")
        if now - flushed > 1:
            file.flush()
            flushed = now


def log_esp(file):
    esp = wiggle.start_esp()
    event("esp: connected")
    garbled = 0
    while True:
        line = esp.readline()
        assert line, "the ESP went quiet"
        words = line.decode(errors="replace").split()
        if len(words) == 5 and words[0] == "c":
            file.write(f"{time.time():.4f},level,{','.join(words[1:])}\n")
        elif len(words) == 4 and words[0] == "d":
            file.write(f"{time.time():.4f},wave,{','.join(words[1:])}\n")
        elif words == ["e"]:
            event("esp: saved a wave")
        else:
            garbled += 1
            assert garbled < 10000 and b"Traceback" not in line, f"the ESP said {line}"


def forever(name, work, path):
    with open(path, "w", buffering=1 << 14) as file:
        said = None
        while True:
            try:
                work(file)
            except (AssertionError, OSError, IndexError, termios.error) as error:  # serial's own errors are OSErrors. No device found is an IndexError
                if repr(error) != said:
                    said = repr(error)
                    event(f"{name}: lost, {said}. Trying again every 3 s")
            file.flush()
            time.sleep(3)


if __name__ == "__main__":
    threading.Thread(target=forever, args=("esp", log_esp, FOLDER / f"esp_{DATE}_drivelog.csv"), daemon=True).start()
    forever("bus", log_bus, FOLDER / f"can_{DATE}_drivelog.log")
