"""Runs on Gale all the time, as the systemd unit car-plug. It needs no desktop, no internet and nobody at the keyboard.

    http://localhost:7441     the dashboard, also when nothing is plugged in or drive.py doesn't run. What belongs to drive.py is passed on to it

When one of the car's devices appears, a chime sounds. It then keeps Gale awake with its lid closed, starts recorder.py, and starts drive.py once all three devices are there, and again whenever it failed. When it failed while steering, a voice says so at once. When the engine is on, it switches pass-through on, so that cruise control can start the lane keeping. A voice says how it is.
When the cable is unplugged while the car stands still, it ends drive.py, and Gale sleeps if its lid is closed. When that happens while driving, it waits for the cable and brings everything back, also while the car moves (Ethan's choice).
When Hyprland runs and the lid is open, it opens the dashboard in Firefox: once when the desktop starts, whenever the lid is opened, and when the cable is plugged in.
It also decides when Gale may sleep with its lid closed (Lid), so that Gale can't fall asleep again before the cable that woke it was found.
start.py and the button on the dashboard can tell it to leave drive.py alone (/hold). That ends when the cable is unplugged, and without a cable it does nothing.

The spoken sentences and the chime are in live/voice/. After a change of PHRASES, run python tools/make_voice.py.
"""
import json
import os
import re
import signal
import subprocess
import threading
import time
import urllib.error
import urllib.request
from pathlib import Path

import start
import web
from car import MOST_AGE
from pilot import CALM

HERE = Path(__file__).parent
PORT = 7441
VOICE = HERE / "voice"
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
    "stopped": "Lane keeping stopped. Take the wheel.",
    "failing": "The program keeps failing. Look at the dashboard.",
    "unplugged": "The cable came out.",
    "ended": "Unplugged. Goodbye.",
}
SHOWN = {   # only on the dashboard, not said
    "idle": "Not plugged in",
    "gone": "Unplugged",
    "held": "Stopped by hand",
    "starting": "Starting",
    "recorded": "A recorded drive is played",
    "switching": "Switching on",
    "hands": "Let go of the wheel, so that it can switch on",
    "switched off": "Switched off",
    "engine off": "The engine is off",
}
# All of these are Claude's guesses, in seconds
STEADY = 2             # for which something has to be so before it is said. The devices don't appear all at once
GONE_PARKED = 5        # without any device until it ends, when the car stood still
GONE_MOVING = 600      # the same when it was moving
RETRY = 3              # from one start to the next, when drive.py reports an error
SILENCE = 15           # without an answer from drive.py until it is started again
ASK_AGAIN = 2          # between two tries to switch pass-through on
FAILURES = 3           # starts in a row that failed, until it says so
SETTLE = 32            # after waking up with the lid closed, for which it waits for a device. systemd-logind itself doesn't act on the lid in the first 30 s, or so its manual says


class Plug:
    """Decides what to do. It touches nothing itself, so that it can be tested."""

    def __init__(self):
        self.plugged = False     # a device was there
        self.held = False        # start.py or the dashboard said to leave drive.py alone
        self.speed = 0.0         # the last one known
        self.gone = None         # since when no device is there
        self.started = self.answered = self.asked = -1e9
        self.failures = 0
        self.steering = False    # a mode that steers was on
        self.lost = False        # drive.py ended in such a mode, or stopped answering, since the last step
        self.on = False          # pass-through or more was on, in this run of drive.py and since the car was switched on
        self.stay_off = False    # switched off on the dashboard, or by a fault: it stays off until the car was off
        self.been_ready = False  # since the cable was plugged in

    def step(self, now, here, stuck, s):
        """here: the devices that are there. stuck: the CAN adapter is in its bootloader. s: what drive.py shows, or None.
        Returns what to do (start, pass, end or None) and how it is (a key of PHRASES or SHOWN)."""
        failed = not s or s["error"] or "mode" not in s
        self.lost = bool(self.steering and failed)
        self.steering = not failed and s["mode"] not in ("off", "pass")
        if s:
            self.answered = now
            if s.get("speed") is not None:
                self.speed = s["speed"]
        if here or stuck:
            self.plugged, self.gone = True, None
        elif not self.plugged:
            return None, "idle"
        else:
            self.gone = self.gone or now
            if now - self.gone > (GONE_MOVING if self.speed else GONE_PARKED):
                return "end", "idle"
            return None, "unplugged" if self.speed else "gone"
        if self.held:
            return None, "held"
        if stuck:
            return None, "bootloader"
        if missing := [name for name in start.LINKS if name not in here]:
            return None, missing[0]

        if s and s["source"]["test"]:
            return None, "recorded"
        if (s and s["error"] and now - self.started > RETRY) or (not s and now - max(self.started, self.answered) > SILENCE):
            self.started = now
            self.failures += 1
            return "start", "starting"
        if failed:
            self.on = False
            return None, "failing" if self.failures > FAILURES else "starting"

        if len(s["missing"]) == len(MOST_AGE):   # all of them, as when the car is switched off. A single one can be late while driving
            self.on = self.stay_off = False
        elif s["mode"] != "off":
            self.on = self.been_ready = True
            self.stay_off, self.failures = False, 0
        elif self.on:
            self.on = False
            self.stay_off = not s["why"].startswith("the ESP")   # when the ESP restarted or was silent for a moment, it may go on
        if s["missing"]:
            return None, "engine off" if self.been_ready else "engine"
        if s["mode"] != "off":
            return None, "ready" if (s["picture"] or {}).get("rate") else "no picture"
        if s["warning"] or s["esp"] == "fault" or (self.stay_off and s["why"]):
            return None, "fault"
        if self.stay_off:
            return None, "switched off"
        if s["speed"] and not self.been_ready:
            return None, "standstill"
        if abs(s["hands"]) >= CALM:
            return None, "hands"
        if now - self.asked > ASK_AGAIN:
            self.asked = now
            return "pass", "switching"
        return None, "switching"


class Lid:
    """Decides whether Gale must stay awake with its lid closed. On 2026-12-31 systemd-logind alone let it sleep again 40 ms after it woke up, before the cable was found. So car-plug always blocks that, and lets go only when nothing is plugged in."""

    def __init__(self, slept):
        self.slept = slept       # seconds of sleep since Gale was switched on
        self.since, self.wait = -1e9, 0

    def block(self, now, slept, closed, busy):
        if slept - self.slept > 0.5:   # it just woke up
            self.slept, self.since, self.wait = slept, now, SETTLE
        if busy or not closed:
            self.since, self.wait = now, 0
            return True
        return now - self.since <= self.wait


# ---- sound

def say(what):
    return subprocess.Popen(["pw-play", VOICE / f"{what.replace(' ', '_')}.wav"])


def loudness():
    """The volume as wpctl takes it and whether it is muted, or None while the sound doesn't run yet, just after Gale was switched on."""
    text = subprocess.run(["wpctl", "get-volume", "@DEFAULT_AUDIO_SINK@"], capture_output=True, text=True).stdout
    found = re.search(r"Volume: ([\d.]+)", text)
    return found and (found[1], "MUTED" in text)


def set_loudness(volume, muted):
    subprocess.run(["wpctl", "set-volume", "@DEFAULT_AUDIO_SINK@", volume], check=True)
    subprocess.run(["wpctl", "set-mute", "@DEFAULT_AUDIO_SINK@", str(int(muted))], check=True)


# ---- the window

def lid_open():
    return "open" in next(Path("/proc/acpi/button/lid").glob("*/state")).read_text()


def slept():
    return time.clock_gettime(time.CLOCK_BOOTTIME) - time.clock_gettime(time.CLOCK_MONOTONIC)


def block_lid():
    return subprocess.Popen(["systemd-inhibit", "--what=handle-lid-switch", "--who=plug.py", "--why=it decides when Gale may sleep", "sleep", "infinity"], start_new_session=True)


def falls_asleep():
    """Whether systemd-logind has begun to let Gale sleep."""
    answer = subprocess.run(["busctl", "get-property", "org.freedesktop.login1", "/org/freedesktop/login1", "org.freedesktop.login1.Manager", "PreparingForSleep"], capture_output=True, text=True, check=True).stdout
    return answer.split()[1] == "true"


def desktop():
    """The Hyprland that runs, as (its name, its Wayland socket), or None."""
    for lock in Path(os.environ["XDG_RUNTIME_DIR"], "hypr").glob("*/hyprland.lock"):
        pid, socket = lock.read_text().split()
        if Path("/proc", pid).exists():
            return lock.parent.name, socket
    return None


def show_dashboard(name, socket, in_front):
    """Open its window. If there is one, go to it when it should be in front. Firefox runs as a unit of its own, or it would end together with this program."""
    windows = json.loads(subprocess.run(["hyprctl", "-i", name, "clients", "-j"], capture_output=True, text=True, check=True).stdout)
    old = [w["address"] for w in windows if w["class"] == "firefox" and w["title"].startswith("Lane keeping")]
    if not old:
        subprocess.run(["systemd-run", "--user", "--quiet", "--collect", f"--setenv=WAYLAND_DISPLAY={socket}", "firefox", "--new-window", f"http://localhost:{PORT}"], check=True)
    elif in_front:
        subprocess.run(["hyprctl", "-i", name, "dispatch", f'hl.dsp.focus({{ window = "address:{old[0]}" }})'], check=True, stdout=subprocess.DEVNULL)


# ---- what goes on

class Watch:
    def __init__(self):
        self.plug = Plug()
        self.turn = threading.Lock()   # held during a tick, so that /hold is only answered when nothing is being started
        self.active = False            # it takes care of the car's programs
        self.volume = None             # how loud it was before
        self.how, self.since, self.said = "idle", time.monotonic(), None
        self.window = None             # the desktop on which the dashboard was opened, since the lid was opened
        self.trouble = ""              # why drive.py ended the last time
        self.lid = Lid(slept())
        self.blocker = None            # the process that keeps Gale from sleeping when its lid is closed
        self.events = []
        self.shown = {}                # for the dashboard. Replaced as a whole

    def note(self, text):
        print(text, flush=True)
        self.events = [*self.events[-29:], [time.time(), text]]

    def begin(self):
        """A device appeared."""
        start.keep_awake()   # first, because with its lid closed Gale sleeps again soon after it woke up. On 2026-12-31 that took 19 s
        self.active, self.window = True, None
        self.note("the car is plugged in")
        if start.systemctl("is-active", "car-recorder").stdout.strip() != "active":
            start.start_recorder()

    def quiet(self):
        """Put the volume back."""
        if self.volume:
            set_loudness(*self.volume)
        self.volume, self.active, self.said = None, False, None

    def end(self):
        """The cable was unplugged."""
        self.note("the car was unplugged")
        if self.volume:
            say("ended").wait()
        self.quiet()
        start.stop_drive()
        subprocess.run(["sync"], check=True)
        self.plug, self.trouble = Plug(), ""
        start.stop_rest()   # last, because Gale may sleep at once

    def tick(self):
        now = time.monotonic()
        here = start.devices()
        stuck = bool(here) and "CAN adapter" not in here and subprocess.run(["lsusb", "-d", BOOTLOADER], stdout=subprocess.DEVNULL).returncode == 0
        if (here or stuck) and not self.active and not self.plug.held:
            self.begin()
        if self.active and self.volume is None and (volume := loudness()):
            self.volume = volume
            set_loudness("1.0", False)   # or the warnings could go unheard
            say("chime")
        s, unit = None, ""
        if self.active:
            s = start.state()
            if s is None and (unit := start.systemctl("is-active", "car-drive").stdout.strip()) in ("failed", "inactive"):
                s = {"error": unit, "source": {"test": ""}}
        do, how = self.plug.step(now, here, stuck, s)
        if self.plug.lost:   # said from here, because drive.py's own tone ends when it is started again
            self.note(PHRASES["stopped"])
            if self.volume:
                say("stopped")
            self.said = None   # so that it says when it is ready again
        if do == "start":
            if s and s["error"] != "inactive":
                self.trouble = subprocess.run(["journalctl", "--user", "-u", "car-drive", "-n", "15", "-o", "cat", "--no-pager"], capture_output=True, text=True).stdout.strip() if unit == "failed" else s["error"].strip()
                self.note(f"drive.py failed: {self.trouble.splitlines()[-1] if self.trouble else 'it said nothing'}")
            self.note("starts drive.py")
            self.show(here, how)
            start.start_drive([])
        elif do == "pass":
            self.note("switches pass-through on")
            start.post(start.ADDRESS + "/set", mode="pass")
        elif do == "end":
            self.end()
        if how != self.how:
            self.how, self.since = how, now
        if how in PHRASES and how != self.said and now - self.since > STEADY and self.volume:
            say(how)
        if how != self.said and now - self.since > STEADY:
            self.said = how
            self.note((PHRASES | SHOWN)[how])
            if how == "ready":
                self.trouble = ""
        self.show(here, how)
        self.open_window(here)
        self.mind_lid(here)

    def show(self, here, how):
        self.shown = {"devices": {name: name in here for name in start.LINKS}, "how": how, "text": (PHRASES | SHOWN)[how], "held": self.plug.held, "trouble": self.trouble, "events": self.events}

    def open_window(self, here):
        if not lid_open():
            self.window = None
        elif (found := desktop()) and found != self.window:
            show_dashboard(*found, in_front=bool(here))
            self.window = found

    def mind_lid(self, here):
        block = self.lid.block(time.monotonic(), slept(), not lid_open(), self.active or bool(here) and not self.plug.held)
        if self.blocker and not block and not falls_asleep():
            self.note("the lid is closed and nothing is plugged in, so Gale may sleep")
            os.killpg(self.blocker.pid, signal.SIGTERM)
            self.blocker.wait()
            self.blocker = None
        elif not self.blocker and (block or falls_asleep()):   # also on the way to sleep, so that it is there when Gale wakes up
            self.blocker = block_lid()

    def hold(self, on):
        with self.turn:
            self.plug.held = on and self.plug.plugged   # with nothing plugged in there is nothing to hold, and the next plug-in should work
            if on:
                self.quiet()

    def run(self):
        try:
            while True:
                with self.turn:
                    self.tick()
                time.sleep(0.25)
        finally:   # also when systemd ends it, with SIGINT
            self.quiet()


# ---- the dashboard

class Page(web.Handler):
    def pass_on(self, body=None):
        """Ask drive.py, and give its answer."""
        request = urllib.request.Request(start.ADDRESS + self.path, body, {"Content-Type": self.headers["Content-Type"]} if body else {})
        try:
            with urllib.request.urlopen(request, timeout=5) as answer:
                numbered = {"X_Number": answer.headers["X-Number"]} if "X-Number" in answer.headers else {}
                self.reply(answer.read(), answer.headers["Content-Type"], **numbered)
        except urllib.error.HTTPError as error:
            self.reply(error.read(), "text/plain", error.code)
        except OSError:
            self.reply(b"drive.py does not run", "text/plain", 503)

    def do_GET(self):
        try:
            if self.path == "/":
                self.reply((HERE / "dashboard.html").read_bytes(), "text/html; charset=utf-8")
            elif self.path == "/state":
                self.reply(json.dumps((start.state() or {}) | {"plug": watch.shown}).encode(), "application/json")
            elif self.path.startswith("/picture.jpg"):
                self.pass_on()
            else:
                self.send_error(404)
        except (BrokenPipeError, ConnectionResetError):   # the browser went away
            self.close_connection = True

    def do_POST(self):
        body = self.rfile.read(int(self.headers["Content-Length"]))
        if self.headers["Content-Type"] != "application/json":   # a page from elsewhere can't send this type without asking first
            return self.send_error(415)
        if self.path == "/hold":         # {"on": true or false}
            watch.hold(json.loads(body)["on"])
            self.reply(b"{}", "application/json")
        else:
            self.pass_on(body)


watch = Watch()

if __name__ == "__main__":
    watch.tick()   # so that there is something to show
    web.serve(Page, PORT)
    watch.run()
