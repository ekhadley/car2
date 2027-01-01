"""Runs plug.py and its dashboard with the real drive.py on a pretend car, through a plug-in, a dropout, a hold and unplugging. Nothing real is connected: python scratch/test_plug.py"""
import json
import subprocess
import sys
import threading
import time
import types
import urllib.request

sys.path.insert(0, "live")
import plug
import start
import web
from fake_car import FakeCar

PORT, plug.PORT = 7599, 7600
DASHBOARD = f"http://127.0.0.1:{plug.PORT}"
VIDEO = "data/drive_2026-12-25_09-47-08"
begun = time.monotonic()
there, car, process, lid, heard = set(), None, None, True, []


def note(what):
    heard.append(what)
    print(f"{time.monotonic() - begun:5.1f} s  {what}", flush=True)


def connect(speed=0.0):
    global car, there
    car, there = FakeCar(speed=speed), set(start.LINKS)


def disconnect():
    global there
    there = set()
    car.unplug_esp()


def stop_drive():
    if process:
        process.kill()
        process.wait()


def start_drive(options):
    global process
    stop_drive()
    note("(starts drive.py)")
    process = subprocess.Popen([sys.executable, "live/drive.py", "--no-record", "--quiet", "--port", str(PORT), "--esp", car.esp_path, "--can", car.can_path, "--video", VIDEO + ".mkv", "--aim", VIDEO + ".aim.json", "--at", "474"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def systemctl(*words):
    return types.SimpleNamespace(stdout="active" if words[1] == "car-recorder" or process and process.poll() is None else "failed" if process else "inactive")


def say(what):
    note(what)
    return subprocess.Popen(["true"])


def shown():
    return json.loads(urllib.request.urlopen(DASHBOARD + "/state").read())


def until(wanted, seconds=20):
    end = time.monotonic() + seconds
    while not wanted():
        assert time.monotonic() < end, (heard, shown()["plug"])
        time.sleep(0.05)


start.ADDRESS, start.devices, start.start_drive, start.stop_drive, start.systemctl = f"http://127.0.0.1:{PORT}", lambda: there, start_drive, stop_drive, systemctl
start.keep_awake, start.stop_rest = lambda: note("(stays awake)"), lambda: note("(may sleep)")
plug.say, plug.loudness, plug.set_loudness = say, lambda: ("0.70", False), lambda *what: note(f"(volume {what[0]})")
plug.lid_open, plug.desktop, plug.show_dashboard = lambda: lid, lambda: ("desk", "wayland-1"), lambda name, socket, in_front: note(f"(window, {'in front' if in_front else 'behind'})")
plug.block_lid = lambda: note("(lid blocked)") or subprocess.Popen(["sleep", "infinity"], start_new_session=True)
plug.falls_asleep = lambda: False
mode = lambda: shown().get("mode")
how = lambda: shown()["plug"]["how"]
try:
    plug.watch.tick()
    web.serve(plug.Page, plug.PORT)
    threading.Thread(target=plug.watch.run, daemon=True).start()
    assert how() == "idle" and "source" not in shown() and b"Gale and the car" in urllib.request.urlopen(DASHBOARD).read()
    assert heard == ["(window, behind)", "(lid blocked)"], heard
    start.post(DASHBOARD + "/hold", on=True)   # with nothing plugged in, this must not keep the next plug-in from working
    heard.clear()
    connect()
    until(lambda: "chime" in heard, 1)
    until(lambda: mode() == "pass")
    until(lambda: "ready" in heard)
    picture = urllib.request.urlopen(DASHBOARD + "/picture.jpg?0")
    assert picture.read()[:2] == b"\xff\xd8" and int(picture.headers["X-Number"]) > 0

    car.say("0B4", FakeCar.steady(25.0)[1][2])
    until(lambda: shown()["speed"] > 20)
    note("(the car moves)")
    disconnect()
    until(lambda: "unplugged" in heard)
    connect(speed=25.0)
    until(lambda: mode() == "pass" and not shown()["error"])
    assert shown()["speed"] > 20
    note("(pass-through is on again, while moving)")

    start.post(DASHBOARD + "/set", mode="lane")
    until(lambda: mode() == "lane")
    time.sleep(0.5)
    ready = heard.count("ready")
    process.kill()
    until(lambda: "stopped" in heard, 3)
    until(lambda: heard.count("(starts drive.py)") == 3)
    until(lambda: mode() == "pass")
    until(lambda: heard.count("ready") == ready + 1)
    note("(drive.py was killed, and is back)")

    car.say("0B4", FakeCar.steady(0.0)[1][2])
    until(lambda: shown()["speed"] == 0)
    start.post(DASHBOARD + "/hold", on=True)
    stop_drive()
    time.sleep(4)
    assert how() == "held" and heard.count("(starts drive.py)") == 3, heard
    start.post(DASHBOARD + "/hold", on=False)
    until(lambda: mode() == "pass")
    note("(held for a while, and started again)")

    lid = False
    time.sleep(1)
    assert plug.watch.blocker
    lid = True
    time.sleep(1)
    lid = False
    disconnect()
    until(lambda: how() == "idle", 10)
    time.sleep(0.5)
    assert heard[-3:] == ["ended", "(volume 0.70)", "(may sleep)"], heard
    assert not plug.watch.blocker, "Gale could not sleep"
    plug.falls_asleep = lambda: True
    time.sleep(1)
    assert plug.watch.blocker, "not blocked for the time after waking up"
    print("ok")
finally:
    stop_drive()
