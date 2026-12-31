"""Switch the relays from the sensor to the ESP32, which passes the driver's push through, and watch it. Run on Gale, with hold.py running, the engine on and hands off the wheel: python scratch/passthrough.py [SECONDS]

For SECONDS (default 60) it watches for a steering fault (0x394), and for shaking: the sensor's difference going back and forth across zero, by more than SWING each way, at least FLIPS times within a second. In both cases it switches back to the sensor. After SECONDS it leaves pass-through on. To switch back: echo off > ~/lanecam/LEVELS
It only listens on the bus.
"""
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent.parent / "live"))
from can_adapter import Adapter

FOLDER = Path.home() / "lanecam"
LEVELS = FOLDER / "LEVELS"
SWING = 150  # mV of difference at the ESP's pins, about 0.9 Nm
FLIPS = 6  # a person turning the wheel back and forth manages about 3
seconds = float(sys.argv[1]) if len(sys.argv) > 1 else 60


def command(text):
    new = LEVELS.with_suffix(".new")
    new.write_text(text)
    new.rename(LEVELS)


def stop(why):
    command("off")
    sys.exit(f"{time.strftime('%H:%M:%S')} {why}: back to the sensor")


bus = {}
adapter = Adapter()
adapter.open(listen_only=True)
end = time.time() + 1
while time.time() < end:
    bus.update(adapter.read(0.1))
assert bus["394"] == "0000", f"the steering has a fault: 0x394 is {bus['394']}"

log = open(max(FOLDER.glob("hold_*.csv")))
rows = [line.split(",") for line in log.read().splitlines()[-30:-1]]
differences = [int(r[5]) - int(r[6]) for r in rows]
total = sum(int(r[5]) + int(r[6]) for r in rows) / len(rows)
print(f"before: difference {min(differences)} to {max(differences)} mV, sum {total:.0f} mV")
assert max(differences) - min(differences) < 60 and abs(differences[-1]) < 100, "the wheel is being pushed"
assert 3300 < total < 3650, "the sensor's signals don't add up"
command("p 0")
print(time.strftime("%H:%M:%S"), "pass-through on", flush=True)
end = time.time() + seconds
side = 0
flips = []
strongest = 0
rest = ""
while time.time() < end:
    bus.update(adapter.read(0.01))
    if bus["394"] != "0000":
        stop(f"STEERING FAULT, 0x394 is {bus['394']}")
    rest += log.read()
    *lines, rest = rest.split("\n")
    for line in lines:
        r = line.split(",")
        difference = int(r[5]) - int(r[6])
        strongest = max(strongest, abs(difference))
        new_side = 1 if difference > SWING else -1 if difference < -SWING else side
        if new_side != side and side:
            flips = [t for t in flips if float(r[0]) - t < 1] + [float(r[0])]
        side = new_side
        if len(flips) >= FLIPS:
            stop("SHAKING")
adapter.close()
print(f"no shaking and no fault in {seconds:.0f} s, pass-through stays on. Strongest push {strongest / 2 / 0.673 / 120:.1f} Nm")
