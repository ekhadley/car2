"""Drive in pass-through without the CAN adapter, and log what the ESP32 says. Run on Gale, before or after plugging the ESP in: python scratch/pass_log.py

THIS SWITCHES THE STEERING OVER TO THE ESP32 BY ITSELF. It never adds a push: it only sends "p 0", once, and then "?", which changes nothing. The ESP needs its MicroPython program, firmware/esp_main.py.

It switches to pass-through when the torque sensor has had power for POWERED seconds (the ignition is on) and nobody has pushed on the wheel for a second. Gale then plays two rising tones.
Three low tones mean that pass-through has ended, and the relays are back at the sensor. It then stays that way until the sensor has been without power, so until the ignition was off. To end pass-through by hand, unplug the ESP.
When only this program stops, the ESP goes on passing the driver's push through.

Without the bus it can't see a steering fault, the speed or the wheel angle. After a fault the computer cuts the sensor's power, which looks the same here as turning the ignition off.

Writes to ~/lanecam:
- esp_DATE_pass.csv: about 35 lines per second, with the levels on black and white, red and green in mV at the ESP's pins, and its slowest loop in microseconds.
- events_DATE_pass.txt: switching, lost connections and wrong answers.
"""
import collections
import glob
import math
import struct
import subprocess
import termios
import time
import wave
from pathlib import Path

import serial

FOLDER = Path.home() / "lanecam"
POWERED = 15  # seconds, so that the engine has probably been started by then
QUIET = 5  # seconds without an answer until the connection counts as lost. The ESP takes about 1 to start
GOOD_SUM = 3300, 3650  # mV, red plus green. As in passthrough.py. Measured: 3480 to 3570 with power, 284 without
NO_POWER = 1000
SOUNDS = {"on": (660, 990), "ended": (330, 330, 330)}


class Watcher:
    def __init__(self, date):
        self.log = open(FOLDER / f"esp_{date}_pass.csv", "w", buffering=1)
        self.log.write("time,mode,black,white,red_mv,green_mv,slowest_us\n")
        self.events = open(FOLDER / f"events_{date}_pass.txt", "w", buffering=1)
        self.said = None
        self.allowed = True  # to switch to pass-through
        self.passing = False
        self.make_sounds()

    def event(self, text):
        line = f"{time.time():.3f} {time.strftime('%H:%M:%S')} {text}"
        print(line, flush=True)
        self.events.write(line + "\n")

    def make_sounds(self):
        for name, notes in SOUNDS.items():
            with wave.open(f"/tmp/pass_{name}.wav", "wb") as f:
                f.setparams((1, 2, 44100, 0, "NONE", ""))
                for pitch in notes:
                    f.writeframes(b"".join(struct.pack("<h", int(25000 * math.sin(2 * math.pi * pitch * k / 44100) * min(1, k / 400, (15000 - k) / 400))) for k in range(15000)))

    def play(self, name):
        subprocess.Popen(["pw-play", f"/tmp/pass_{name}.wav"])

    def ended(self, why):
        self.event(f"PASS-THROUGH ENDED: {why}. Back to the sensor until the ignition was off")
        self.play("ended")
        self.passing = self.allowed = False

    def follow(self, esp):
        """Talk to the ESP until the connection is lost."""
        mode, heard = None, time.time()
        power_since = no_power_since = None
        recent = collections.deque()  # time and red minus green, of the last second
        while True:
            now = time.time()
            differences = [d for _, d in recent]
            calm = len(differences) > 15 and max(differences) - min(differences) < 60 and abs(differences[-1]) < 100  # as in passthrough.py
            if mode == "fault":
                command = "off"
            elif mode == "off" and self.allowed and power_since and now - power_since > POWERED and calm:
                command = "p 0"
            else:
                command = "?"
            esp.write(command.encode() + b"\n")
            line = esp.readline()
            now = time.time()
            words = line.decode(errors="replace").split()
            if len(words) != 6 or words[0] not in ("off", "on", "pass", "fault") or not all(w.isdigit() for w in words[1:]):
                if line:
                    self.event(f"the ESP answered {line} to {command!r}")
                assert now - heard < QUIET, "the ESP went quiet"
                esp.write(b"\n")  # ends a command that arrived without its end
                time.sleep(0.03)
                esp.reset_input_buffer()
                continue
            heard = now
            self.log.write(f"{now:.4f},{','.join(words)}\n")
            red, green = int(words[3]), int(words[4])

            if words[0] != mode:
                mode = words[0]
                self.event(f"ESP: {mode}, red {red} and green {green} mV")
                if mode == "pass":
                    self.passing = True
                    self.play("on")
                elif self.passing and mode in ("off", "fault"):
                    self.ended(f"the ESP says {mode}")

            recent.append((now, red - green))
            while now - recent[0][0] > 1:
                recent.popleft()
            if GOOD_SUM[0] < red + green < GOOD_SUM[1]:
                if power_since is None:
                    power_since = now
                    self.event("the sensor has power")
                no_power_since = None
            else:
                power_since = None
                no_power_since = (no_power_since or now) if red + green < NO_POWER else None
                if no_power_since and now - no_power_since > 1 and not self.allowed:
                    self.allowed = True
                    self.event("the sensor is without power: the ignition is off, or the steering has a fault")
            time.sleep(0.015)

    def run(self):
        while True:
            try:
                ports = glob.glob("/dev/serial/by-id/*CP2102*")
                assert ports, "the ESP is not plugged in"
                with serial.Serial(ports[0], 115200, timeout=0.15) as esp:  # opening it does not restart the ESP, as long as DTR and RTS stay equal
                    self.event("ESP plugged in")
                    self.said = None
                    self.follow(esp)
            except (AssertionError, OSError, termios.error) as error:  # serial's own errors are OSErrors
                if repr(error) != self.said:
                    self.said = repr(error)
                    self.event(f"{self.said}. Trying again every second")
                if self.passing:
                    self.ended("lost the connection to the ESP")
            time.sleep(1)


if __name__ == "__main__":
    Watcher(time.strftime("%Y-%m-%d_%H-%M-%S")).run()
