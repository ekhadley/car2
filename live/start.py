"""Start drive.py on Gale, or start it again with the code that is there now. From Tav, use tools/gale.py, which also brings the newest code.

    python live/start.py [OPTIONS OF drive.py]
    python live/start.py --status       only say how it is
    python live/start.py --stop         end everything but the dashboard, until the cable is plugged in again or this is run without options
    python live/start.py --flash        end drive.py and install the ESP's program

It refuses while the car moves or the program steers, because a restart switches the relays off for a few seconds.
Everything runs as systemd units, so it outlives the connection and the terminal: car-drive, car-recorder, and car-awake, which keeps Gale awake with its lid closed. After --stop, Gale sleeps when its lid is closed.
A fourth unit, car-plug (plug.py), runs all the time. It shows the dashboard and starts the others when the cable is plugged in, so in the car none of this is needed. With options, it is told to leave drive.py alone.
Afterwards it switches pass-through on if the car's engine is on, it stands still and nobody holds the wheel. Without the car it stays off.
"""
import glob
import json
import subprocess
import sys
import time
import urllib.request
from pathlib import Path

PROJECT = Path(__file__).parent.parent
DASHBOARD = "http://localhost:7441"   # plug.py, which passes on what drive.py shows
PORT = 7442                           # drive.py itself, when it is started from here
ADDRESS = f"http://localhost:{PORT}"
PYTHON = PROJECT / ".venv/bin/python"
LINKS = {"camera": "/dev/v4l/by-id/*1080P_Pro_Stream*index0", "ESP": "/dev/serial/by-id/*CP2102*", "CAN adapter": "/dev/serial/by-id/*CANable2*"}   # as drive.py finds them


def devices():
    """Which of the car's devices are ready to be opened."""
    return {name for name, link in LINKS.items() if glob.glob(link)}


def state():
    """What drive.py shows on its dashboard, or None when it doesn't run."""
    try:
        return json.loads(urllib.request.urlopen(ADDRESS + "/state", timeout=2).read())
    except OSError:
        return None


def systemctl(*words):
    return subprocess.run(["systemctl", "--user", *words], capture_output=True, text=True)


def unit(name, *command):
    systemctl("reset-failed", name)
    subprocess.run(["systemd-run", "--user", "--quiet", "--unit", name, f"--working-directory={PROJECT}", *command], check=True)


def busy(s):
    """Why it must not be restarted now, or ""."""
    if s is None or s.get("error") or s["source"]["test"]:   # it doesn't run, or it plays a recorded drive
        return ""
    if s.get("speed"):
        return f"the car moves, at {s['speed'] * 2.237:.0f} mph"
    return f"it is in the mode {s['mode']}" if s.get("mode") in ("lane", "angle", "push") else ""


def stop_drive():
    """Ends it as Ctrl+C does, so that it switches the relays off and finishes the recording."""
    systemctl("kill", "-s", "INT", "car-drive")
    end = time.monotonic() + 8
    while systemctl("is-active", "car-drive").stdout.strip() in ("active", "deactivating") and time.monotonic() < end:
        time.sleep(0.2)
    systemctl("stop", "car-drive")


def keep_awake():
    if systemctl("is-active", "car-awake").stdout.strip() != "active":
        unit("car-awake", "systemd-inhibit", "--what=sleep:idle:handle-lid-switch", "--who=start.py", "--why=in the car", "sleep", "infinity")


def start_recorder():
    systemctl("stop", "car-recorder")
    unit("car-recorder", "-p", "Restart=always", "-p", "RestartSec=2", PYTHON, "-u", "live/recorder.py")


def start_drive(options):
    stop_drive()
    unit("car-drive", PYTHON, "-u", "live/drive.py", "--port", str(PORT), *options)


def stop_rest():
    systemctl("stop", "car-recorder", "car-awake")
    systemctl("reset-failed", "car-drive")


def problems(s, parts):
    """What is not as it should be, once it runs."""
    if s is None:
        return ["drive.py does not answer"]
    if s["error"]:
        return [s["error"].strip().splitlines()[-1]]
    if "mode" not in s:   # its dashboard answers before the main loop runs
        return ["drive.py is still starting"]
    found = []
    if "camera" in parts and not (s.get("picture") or {}).get("rate"):
        found.append("no pictures from the camera")
    if s.get("missing"):
        found.append(f"no {', '.join('0x' + i for i in s['missing'])} from the car. Is the ignition on?")
    if s.get("warning"):
        found.append("the car reports a steering fault")
    if s.get("esp") == "fault":
        found.append("the torque sensor's signals don't add up")
    return found


def say(s, parts):
    """Print how it is. Returns whether something is wrong."""
    if s and not s["error"]:
        picture = s.get("picture") or {}
        print(f"running with {', '.join(parts)}. Mode {s['mode']}{', ' + s['why'] if s['why'] else ''}. ESP: {s['esp']}, {s['garbled']} garbled lines. Pictures per second: {picture.get('rate')}")
    found = problems(s, parts)
    for problem in found:
        print("PROBLEM:", problem)
    return bool(found)


def car_plug():
    """What plug.py shows, or None when it doesn't run."""
    try:
        return json.loads(urllib.request.urlopen(DASHBOARD + "/state", timeout=2).read())["plug"]
    except OSError:
        return None


def post(address, **what):
    urllib.request.urlopen(urllib.request.Request(address, json.dumps(what).encode(), {"Content-Type": "application/json"}), timeout=20)


if __name__ == "__main__":
    options = sys.argv[1:]
    if options == ["--status"]:
        s, plug = state(), car_plug()
        print(f"plug.py: {plug['text']}. There: {', '.join(name for name, there in plug['devices'].items() if there) or 'no device'}" if plug else "PROBLEM: plug.py does not run")
        sys.exit(say(s, (s or {}).get("parts", [])))
    parts = options[options.index("--only") + 1].split(",") if "--only" in options else ["camera", "car", "esp"]
    if reason := busy(state()):
        sys.exit(f"left as it is: {reason}")
    if options and car_plug():
        post(DASHBOARD + "/hold", on=True)   # or it would start drive.py again
    if options == ["--stop"]:
        stop_drive()
        stop_rest()
        sys.exit()
    if options == ["--flash"]:
        keep_awake()
        stop_drive()
        sys.exit(subprocess.run(["uvx", "--offline", "--python", "3.13", "platformio", "run", "-t", "upload"], cwd=PROJECT / "firmware/esp").returncode)
    if options:
        keep_awake()
        start_recorder()
        start_drive(options)
    else:
        if missing := LINKS.keys() - devices():
            sys.exit(f"not there: {', '.join(missing)}")
        systemctl("stop", "car-plug")
        stop_drive()
        subprocess.run(["systemctl", "--user", "start", "car-plug"], check=True)   # it starts the rest
    end = time.monotonic() + 15
    while problems(s := state(), parts) and time.monotonic() < end and not (s and s["error"]):
        time.sleep(0.3)
    if not problems(s, parts) and "esp" in parts and s["mode"] == "off" and s["speed"] == 0 and abs(s["hands"]) < 0.6:
        post(ADDRESS + "/set", mode="pass")
        time.sleep(0.8)
        s = state()
    sys.exit(say(s, parts))
