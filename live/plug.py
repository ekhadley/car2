"""Runs on Gale for as long as the car's USB cable is plugged in, so that nobody has to touch the laptop. The systemd unit car-plug does this when one of the car's devices appears (90-car.rules).

It keeps Gale awake with its lid closed, starts drive.py and recorder.py, and starts drive.py again when it failed. Once the engine is on, it switches pass-through on, so that cruise control can start the lane keeping. It says how it is with a voice, and opens the dashboard in Firefox whenever the lid is open or gets opened.
When the cable is unplugged while the car stands still, it ends everything, and Gale sleeps if its lid is closed. When that happens while driving, it waits for the cable and brings everything back, also while the car moves (Ethan's choice).

The spoken sentences are in live/voice/. After a change of PHRASES, run python tools/make_voice.py.
"""
import json
import re
import subprocess
import time
import urllib.request
from pathlib import Path

import start
from pilot import CALM

VOICE = Path(__file__).parent / "voice"
BOOTLOADER = "0483:df11"   # what the CAN adapter calls itself when it starts in its bootloader. On 2026-12-31 it did that twice, each time about a second after the hub was unplugged
PHRASES = {
    "ready": "Lane keeping is ready.",
    "engine": "Connected. Waiting for the engine.",
    "standstill": "Connected. It switches on when you stop.",
    "camera": "The camera is missing.",
    "ESP": "The steering box is missing.",
    "CAN adapter": "The car adapter is missing.",
    "bootloader": "The car adapter is stuck. Unplug the cable for five seconds, then plug it in again.",
    "no picture": "The camera sends no picture.",
    "fault": "Steering fault. Lane keeping stays off.",
    "failing": "The program keeps failing. Look at the dashboard.",
    "unplugged": "The cable came out.",
    "ended": "Unplugged. Goodbye.",
}
# All of these are Claude's guesses, in seconds
STEADY = 2             # for which something has to be so before it is said. The devices don't appear all at once
GONE_PARKED = 5        # without any device until it ends, when the car stood still
GONE_MOVING = 600      # the same when it was moving
RETRY = 3              # from one start to the next, when drive.py reports an error
SILENCE = 15           # without an answer from drive.py until it is started again
ASK_AGAIN = 2          # between two tries to switch pass-through on
FAILURES = 3           # starts in a row that failed, until it says so


class Plug:
    """Decides what to do. It touches nothing itself, so that it can be tested."""

    def __init__(self):
        self.speed = 0.0         # the last one known
        self.gone = None         # since when no device is there
        self.started = self.answered = self.asked = -1e9
        self.failures = 0
        self.on = False          # pass-through or more was on, in this run of drive.py and since the car was switched on
        self.hold = False        # switched off on the dashboard, or by a fault: it stays off until the car was off
        self.been_ready = False  # since the cable was plugged in

    def step(self, now, here, stuck, s):
        """here: the devices that are there. stuck: the CAN adapter is in its bootloader. s: what drive.py shows, or None.
        Returns what to do (start, pass, end or None) and how it is (a key of PHRASES, something that isn't said, or None when that is unclear)."""
        if s:
            self.answered = now
            if s.get("speed") is not None:
                self.speed = s["speed"]
        if here or stuck:
            self.gone = None
        else:
            self.gone = self.gone or now
            if now - self.gone > (GONE_MOVING if self.speed else GONE_PARKED):
                return "end", None
            return None, "unplugged" if self.speed else None
        if stuck:
            return None, "bootloader"
        if missing := [name for name in start.LINKS if name not in here]:
            return None, missing[0]

        if s and s["source"]["test"]:   # someone plays a recorded drive
            return None, None
        if (s and s["error"] and now - self.started > RETRY) or (not s and now - max(self.started, self.answered) > SILENCE):
            self.started = now
            self.failures += 1
            return "start", None
        if not s or s["error"] or "mode" not in s:
            self.on = False
            return None, "failing" if self.failures > FAILURES else None

        if s["missing"]:
            self.on = self.hold = False
            return None, "engine off" if self.been_ready else "engine"
        if s["mode"] != "off":
            self.on = self.been_ready = True
            self.hold, self.failures = False, 0
            return None, "ready" if (s["picture"] or {}).get("rate") else "no picture"
        if self.on:
            self.on = False
            self.hold = not s["why"].startswith("the ESP")   # when the ESP restarted or was silent for a moment, it may go on
        if s["warning"] or s["esp"] == "fault" or (self.hold and s["why"]):
            return None, "fault"
        if self.hold:
            return None, "switched off"
        if s["speed"] and not self.been_ready:
            return None, "standstill"
        if abs(s["hands"]) < CALM and now - self.asked > ASK_AGAIN:
            self.asked = now
            return "pass", None
        return None, None


def say(what):
    return subprocess.Popen(["pw-play", VOICE / f"{what.replace(' ', '_')}.wav"])


def loudness():
    """The volume as wpctl takes it, and whether it is muted."""
    text = subprocess.run(["wpctl", "get-volume", "@DEFAULT_AUDIO_SINK@"], capture_output=True, text=True, check=True).stdout
    return re.search(r"[\d.]+", text)[0], "MUTED" in text


def set_loudness(volume, muted):
    subprocess.run(["wpctl", "set-volume", "@DEFAULT_AUDIO_SINK@", volume], check=True)
    subprocess.run(["wpctl", "set-mute", "@DEFAULT_AUDIO_SINK@", str(int(muted))], check=True)


def lid_open():
    return "open" in next(Path("/proc/acpi/button/lid").glob("*/state")).read_text()


def show_dashboard():
    """Go to its window, or open one. Firefox runs as a unit of its own, or it would end together with this program."""
    windows = json.loads(subprocess.run(["hyprctl", "clients", "-j"], capture_output=True, text=True, check=True).stdout)
    if old := [w["address"] for w in windows if w["class"] == "firefox" and w["title"].startswith("Lane keeping")]:
        subprocess.run(["hyprctl", "dispatch", f'hl.dsp.focus({{ window = "address:{old[0]}" }})'], check=True)
    else:
        subprocess.run(["systemd-run", "--user", "--quiet", "--collect", "firefox", "--new-window", start.ADDRESS], check=True)


def watch():
    plug = Plug()
    shown = False   # the dashboard, since the lid was opened
    said, news, since = None, None, time.monotonic()
    while True:
        now = time.monotonic()
        here = start.devices()
        stuck = "CAN adapter" not in here and subprocess.run(["lsusb", "-d", BOOTLOADER], stdout=subprocess.DEVNULL).returncode == 0
        s = start.state()
        do, how = plug.step(now, here, stuck, s)
        if not lid_open():
            shown = False
        elif s and not shown:
            print("shows the dashboard", flush=True)
            show_dashboard()
            shown = True
        if do:
            print(do, flush=True)
        if do == "start":
            start.start_drive([])
        elif do == "pass":
            urllib.request.urlopen(urllib.request.Request(start.ADDRESS + "/set", json.dumps({"mode": "pass"}).encode(), {"Content-Type": "application/json"}), timeout=2)
        elif do == "end":
            say("ended").wait()
            return
        if how != news:
            news, since = how, now
        if how and how != said and now - since > STEADY:
            said = how
            print(how, flush=True)
            if how in PHRASES:
                say(how)
        time.sleep(0.25)


if __name__ == "__main__":
    start.keep_awake()   # first, because with its lid closed Gale sleeps again soon after it woke up. On 2026-12-31 that took 19 s
    before = loudness()
    set_loudness("1.0", False)   # or its warnings could go unheard
    try:
        if start.systemctl("is-active", "car-recorder").stdout.strip() != "active":
            start.start_recorder()
        watch()
        start.stop_drive()
        subprocess.run(["sync"], check=True)
    finally:   # also when start.py ends it, with SIGINT
        set_loudness(*before)
    start.stop_rest()   # last, because Gale may sleep at once
