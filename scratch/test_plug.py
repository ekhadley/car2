"""Runs plug.py with the real drive.py on a pretend car, through a plug-in, a dropout and unplugging. Nothing real is connected: python scratch/test_plug.py"""
import subprocess
import sys
import threading
import time

sys.path.insert(0, "live")
import plug
import start
from fake_car import FakeCar

PORT = 7599
started = time.monotonic()
there, car, process, heard = set(), None, None, []


def note(what):
    heard.append(what)
    print(f"{time.monotonic() - started:5.1f} s  {what}", flush=True)


def connect(speed=0.0):
    global car, there
    car, there = FakeCar(speed=speed), set(start.LINKS)


def disconnect():
    global there
    there = set()
    car.unplug_esp()


def start_drive(options):
    global process
    if process:
        process.kill()
        process.wait()
    note("(starts drive.py)")
    process = subprocess.Popen([sys.executable, "live/drive.py", "--no-record", "--quiet", "--port", str(PORT), "--only", "car,esp", "--esp", car.esp_path, "--can", car.can_path], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def say(what):
    note(what)
    return subprocess.Popen(["true"])


def until(wanted, seconds=20):
    end = time.monotonic() + seconds
    while not wanted():
        assert time.monotonic() < end, (heard, start.state())
        time.sleep(0.05)


lid = True
plug.lid_open, plug.show_dashboard = lambda: lid, lambda: note("(dashboard)")
start.ADDRESS, start.devices, start.start_drive, plug.say = f"http://127.0.0.1:{PORT}", lambda: there, start_drive, say
mode = lambda: (start.state() or {}).get("mode")
try:
    connect()
    watching = threading.Thread(target=plug.watch, daemon=True)
    watching.start()
    until(lambda: mode() == "pass")
    note("(pass-through is on)")
    until(lambda: "no picture" in heard)   # the pretend car has no camera
    car.say("0B4", FakeCar.steady(25.0)[1][2])
    until(lambda: start.state()["speed"] > 20)
    note("(the car moves)")
    disconnect()
    until(lambda: "unplugged" in heard)
    connect(speed=25.0)
    until(lambda: mode() == "pass" and not start.state()["error"])
    assert start.state()["speed"] > 20
    note("(pass-through is on again, while moving)")
    car.say("0B4", FakeCar.steady(0.0)[1][2])
    until(lambda: start.state()["speed"] == 0)
    note("(the car stands still)")
    assert heard.count("(dashboard)") == 1, heard
    lid = False
    time.sleep(1)
    lid = True
    time.sleep(1)
    disconnect()
    until(lambda: not watching.is_alive())
    assert heard.count("(starts drive.py)") == 2 and heard.count("(dashboard)") == 2 and heard[-1] == "ended", heard
    print("ok")
finally:
    if process:
        process.kill()
