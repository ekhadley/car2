"""Records on Gale what goes on around drive.py: USB connections, the network, sleep, the battery, and what the programs say. start.py runs it.

    python live/recorder.py
    python live/recorder.py --last 10      print the events of the last 10 minutes

It writes data/health_DATE.jsonl, with one event per line: {"t": unix time, "kind": usb, sleep, network, program, power or car, "text": what happened}. Every 5 seconds comes a line of the kind "sample", with the battery, the network, the temperature and what drive.py says about its connections. tools/report.py puts them on the same clock as a drive.
While drive.py runs, two low tones say that a camera, ESP or CAN adapter dropped out, or that drive.py ended by itself. When the car stands still, that also goes to the phone, through Camp on Tav. When all three devices go away while the car stands still, somebody unplugged the cable, and it says nothing.
"""
import json
import re
import subprocess
import sys
import threading
import time
import urllib.request
import wave
from pathlib import Path

import numpy as np

DATA = Path(__file__).parent.parent / "data"
DEVICES = {"046d:0894": "camera", "10c4:ea60": "ESP", "16d0:117e": "CAN adapter"}
SAMPLE = 5         # seconds
PHONE_PAUSE = 60   # seconds between two messages to the phone


class Events:
    """Picks what matters out of the system's journal. It remembers which device is at which USB port."""

    def __init__(self, ports):
        self.ports = ports   # "2-1": "camera"

    def read(self, entry):
        """An entry as journalctl -o json gives it. Returns (kind, text, the device that was lost or None), or None if it doesn't matter."""
        text = entry.get("MESSAGE")
        if not isinstance(text, str):
            return None
        source, unit = entry.get("SYSLOG_IDENTIFIER", ""), entry.get("_SYSTEMD_USER_UNIT") or entry.get("USER_UNIT") or ""
        if source == "kernel":
            if found := re.match(r"usb (\S+): New USB device found, idVendor=(\w+), idProduct=(\w+)", text):
                port, vendor, product = found.groups()
                self.ports[port] = DEVICES.get(f"{vendor}:{product}", f"{vendor}:{product}")
                return "usb", f"{self.ports[port]} connected at {port}", None
            if found := re.match(r"usb (\S+): USB disconnect", text):
                device = self.ports.pop(found[1], "unknown device")
                return "usb", f"{device} gone from {found[1]}", device
            if re.match(r"(usb|hub|uvcvideo|cp210x|cdc_acm|xhci_hcd) .*(error|fail|not accepting|over-current|reset|disabled|cannot|unable)", text, re.I):
                return "usb", text, None
            if text.startswith("PM: suspend"):
                return "sleep", text, None
        elif source == "systemd-logind" and re.match(r"Lid |Suspending|Power key", text):
            return "sleep", text, None
        elif source == "NetworkManager":
            if found := re.search(r"device \((wl\w+)\): state change: \S+ -> (activated|disconnected|failed) \(reason '([^']+)'", text):
                return "network", f"{found[1]} {found[2]}, {found[3]}", None
        elif unit in ("car-drive.service", "car-start.service"):
            return "program", f"{unit.removesuffix('.service')}: {text}", None
        return None


def connected():
    """The devices at each USB port now."""
    ports = {}
    for path in Path("/sys/bus/usb/devices").glob("*/idVendor"):
        key = f"{path.read_text().strip()}:{(path.parent / 'idProduct').read_text().strip()}"
        ports[path.parent.name] = DEVICES.get(key, key)
    return ports


def unplugged():
    """Whether none of the car's devices is there."""
    return not set(connected().values()) & set(DEVICES.values())


def drive_state():
    """What drive.py shows on its dashboard, or None when it doesn't run."""
    try:
        return json.loads(urllib.request.urlopen("http://localhost:7441/state", timeout=1).read())
    except OSError:
        return None


def sample(state):
    battery = Path("/sys/class/power_supply/BAT0")
    temperatures = [int(p.read_text()) / 1000 for p in Path("/sys/class/hwmon").glob("*/temp1_input") if (p.parent / "name").read_text().strip() == "amdgpu"]
    networks = subprocess.run(["nmcli", "-t", "-f", "ACTIVE,SIGNAL", "device", "wifi", "list", "--rescan", "no"], capture_output=True, text=True).stdout.split()
    picture = (state or {}).get("picture") or {}
    return {
        "battery": int((battery / "capacity").read_text()), "battery_status": (battery / "status").read_text().strip(), "watts": round(int((battery / "power_now").read_text()) / 1e6, 1),
        "wifi_percent": next((int(n.split(":")[1]) for n in networks if n.startswith("yes")), None), "temperature": max(temperatures, default=None), "load": float(Path("/proc/loadavg").read_text().split()[0]),
        "devices": sorted(set(connected().values()) & set(DEVICES.values())),
        "drive": state and {**{k: state.get(k) for k in ("name", "mode", "speed", "lost", "garbled", "readings_lost", "longest", "slowest", "error")}, "pictures_per_second": picture.get("rate"), "picture_delay": picture.get("delay")},
    }


class Recorder:
    def __init__(self, path):
        self.file = open(path, "w", buffering=1)
        self.lock = threading.Lock()
        self.state, self.speed, self.phoned = None, 0.0, -1e9

    def write(self, t, kind, **what):
        with self.lock:
            self.file.write(json.dumps({"t": round(t, 3), "kind": kind, **what}) + "\n")

    def alert(self, text):
        if self.speed == 0:
            time.sleep(1)   # the devices don't go away all at once
            if unplugged():
                return
        subprocess.Popen(["pw-play", "/tmp/recorder_alert.wav"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        if self.speed == 0 and time.monotonic() - self.phoned > PHONE_PAUSE:
            self.phoned = time.monotonic()
            subprocess.Popen(["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=5", "tav", f".local/bin/camp notify 'Car: {text}'"], stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    def follow_journal(self):
        events = Events(connected())
        journal = subprocess.Popen(["journalctl", "-f", "-n", "0", "-o", "json"], stdout=subprocess.PIPE, text=True)
        for line in journal.stdout:
            entry = json.loads(line)
            if found := events.read(entry):
                kind, text, lost = found
                self.write(int(entry["__REALTIME_TIMESTAMP"]) / 1e6, kind, text=text)
                if lost in DEVICES.values() and self.state is not None:
                    self.alert(f"{lost} disconnected")
        raise RuntimeError("the journal ended")

    def watch(self):
        """Sees changes of drive.py and the charger every second, and writes a sample every 5."""
        charging, sampled = None, -1e9
        while True:
            before, self.state = self.state, drive_state()
            if self.state and self.state.get("speed") is not None:
                self.speed = self.state["speed"]
            now = time.time()
            if (before is None) != (self.state is None):
                self.write(now, "program", text=f"drive.py {'answers' if self.state else 'is gone'}")
            error = self.state and self.state.get("error")
            if error and not (before and before.get("error")):
                self.write(now, "program", text=f"drive.py stopped: {error.strip().splitlines()[-1]}")
                self.alert("drive.py stopped, " + re.sub(r"[^\w .,:-]", "", error.strip().splitlines()[-1]))
            for key, words in (("warning", "steering fault"), ("missing", "messages missing from the car")):
                was, is_ = before and before.get(key), self.state and self.state.get(key)
                if (is_ or None) != (was or None) and before and self.state:
                    self.write(now, "car", text=f"{words}: {is_ or 'over'}")
            if now - sampled > SAMPLE:
                sampled = now
                values = sample(self.state)
                self.write(now, "sample", **values)
                if values["battery_status"] != charging:
                    charging = values["battery_status"]
                    self.write(now, "power", text=f"battery {charging.lower()} at {values['battery']}%")
            time.sleep(1)


if __name__ == "__main__":
    if sys.argv[1:2] == ["--last"]:
        for path in sorted(DATA.glob("health_*.jsonl")):
            for event in map(json.loads, open(path)):
                if event["kind"] != "sample" and event["t"] > time.time() - 60 * float(sys.argv[2]):
                    print(time.strftime("%H:%M:%S", time.localtime(event["t"])), event["kind"], event["text"])
        sys.exit()
    t = np.arange(int(0.25 * 44100)) / 44100
    tone = np.sin(2 * np.pi * 300 * t) * np.minimum(1, np.minimum(t, t[-1] - t) / 0.01)
    with wave.open("/tmp/recorder_alert.wav", "wb") as f:
        f.setparams((1, 2, 44100, 0, "NONE", ""))
        f.writeframes((np.concatenate([tone, tone]) * 20000).astype("<i2").tobytes())
    recorder = Recorder(DATA / time.strftime("health_%Y-%m-%d_%H-%M-%S.jsonl"))
    threading.Thread(target=recorder.watch, daemon=True).start()
    recorder.follow_journal()
