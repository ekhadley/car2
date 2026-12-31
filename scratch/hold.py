"""Keep the ESP32 going between the torque sensor and the steering computer. Run on Gale: tmux new -d -s hold "python -u scratch/hold.py >> hold.out 2>&1"

It restarts the ESP, with the relays off, and then sends the command in the file ~/lanecam/LEVELS about 35 times a second. The file can be changed while this runs:
- "off": the relays are off and the sensor is connected to the computer. This writes that at the start.
- "p 0": the relays are on, and the ESP passes the driver's push through. "p 5" adds 5 steps of push to it. passthrough.py, push.py and hold_angle.py do this.
- "crash" or "hang": break the ESP's program on purpose. This stops then too.
It prints every missing or wrong answer, and stops after MOST_BAD in a row.
The ESP's answers go to ~/lanecam/hold_DATE.csv. When this stops, the ESP drops the added push within 0.2 s and goes on passing the driver's push through.
"""
import glob
import time
from pathlib import Path

import serial

FOLDER = Path.home() / "lanecam"
LEVELS = FOLDER / "LEVELS"
MODES = {"o": ("off",), "p": ("on", "pass")}
MOST_BAD = 3  # answers in a row. A character gets lost on the USB line now and then
LEVELS.write_text("off")
esp = serial.Serial(glob.glob("/dev/serial/by-id/*CP2102*")[0], 115200, timeout=0.15)
esp.dtr = False
esp.rts = True  # restart the ESP
time.sleep(0.1)
esp.rts = False
end = time.time() + 5
while esp.readline().strip() != b"ready":
    assert time.time() < end, "the ESP did not start"

said = None
bad = 0
with open(FOLDER / time.strftime("hold_%Y-%m-%d_%H-%M-%S.csv"), "w", buffering=1) as log:
    log.write("time,command,mode,black,white,red_mv,green_mv,slowest_us\n")
    while True:
        command = LEVELS.read_text().strip()
        esp.write(command.encode() + b"\n")
        line = esp.readline()
        answer = line.decode(errors="replace").split()
        if len(answer) != 6 or answer[0] not in MODES.get(command[0], ()):
            bad += 1
            print(f"{time.strftime('%H:%M:%S')} the ESP answered {line} to {command!r}", flush=True)
            if bad == MOST_BAD:
                esp.timeout = 2  # what comes next tells whether the ESP restarted, and why
                raise SystemExit(f"{MOST_BAD} bad answers in a row, stopped. Then came {esp.read(2000)}")
            esp.write(b"\n")  # ends a command that arrived without its end
            time.sleep(0.03)
            esp.reset_input_buffer()
            continue
        bad = 0
        log.write(f"{time.time():.4f},{command},{','.join(answer)}\n")
        if command != said:
            print(time.strftime("%H:%M:%S"), command, "->", *answer)
            said = command
        time.sleep(0.015)
