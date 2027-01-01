"""Try drive.py against a pretend car and ESP (fake_car.py), including failures: python live/test_drive.py [NAME...]. Nothing real is connected or moved.

Each test starts the whole program on a pretend car: parked, in the recorded drive of 2026-12-25 with its video, or standing still with that video. The replay_ tests let drive.py start the pretend car itself, as the dashboard does for a recorded drive.
"""
import http.client
import json
import subprocess
import sys
import time
import urllib.error
import urllib.request
from concurrent.futures import ThreadPoolExecutor

from fake_car import FakeCar, esp_core, write

DRIVE = "drive_2026-12-25_09-47-08"
VIDEO, CAN, AIM = f"data/{DRIVE}.mkv", "data/can_2026-12-25_09-47-09.log", f"data/{DRIVE}.aim.json"
AT = 474  # seconds into that drive. It is open road from about 405 to 500, and the lane is found all the time from 480 to 495


class Running:
    """drive.py on a pretend car."""

    def __init__(self, kind, port):
        self.address = f"http://127.0.0.1:{port}"
        if kind == "replay":   # the options for the real car lead nowhere, so switching to it can't reach a real one
            self.car = None
            self.process = subprocess.Popen([sys.executable, "live/drive.py", "--no-record", "--quiet", "--port", str(port), "--only", "car,esp", "--esp", "/nowhere", "--can", "/nowhere", "--test", DRIVE, "--at", str(AT)], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            self.started(lambda s: s.get("angle") is not None and not s["missing"] and s["picture"], 20)
            return
        driving = kind == "driving"
        self.car = FakeCar(CAN, AT - 1) if driving else FakeCar()   # the video started a second before the log
        command = [sys.executable, "live/drive.py", "--no-record", "--quiet", "--port", str(port), "--esp", self.car.esp_path, "--can", self.car.can_path]
        self.process = subprocess.Popen(command + (["--video", VIDEO, "--aim", AIM, "--at", str(AT)] if kind != "parked" else ["--only", "car,esp"]), stdout=subprocess.DEVNULL)
        self.started(lambda s: s.get("angle") is not None and not s["missing"], 15)

    def started(self, wanted, seconds):
        try:
            self.until(wanted, seconds)
        except AssertionError:
            self.close()   # or it would keep its port, and the next run would talk to it
            raise

    def state(self):
        try:
            return json.loads(urllib.request.urlopen(self.address + "/state", timeout=2).read())
        except (OSError, http.client.HTTPException):
            return {}   # not up yet, or just starting again

    def post(self, path, **what):
        urllib.request.urlopen(urllib.request.Request(self.address + path, json.dumps(what).encode(), {"Content-Type": "application/json"}))

    def set(self, **what):
        self.post("/set", **what)

    def until(self, wanted, seconds=5):
        """Wait until the state is as wanted. Returns how long that took."""
        start = time.monotonic()
        while time.monotonic() - start < seconds:
            state = self.state()
            if state and wanted(state):
                return time.monotonic() - start
            time.sleep(0.02)
        raise AssertionError(f"not within {seconds} s: {({k: v for k, v in state.items() if k not in ('picture', 'rows', 'steering')})}")

    def on(self, mode, **settings):
        self.set(mode="pass")
        self.until(lambda s: s["state"] == "pass" and s["esp"] == "pass")
        self.set(**settings, mode=mode)

    def push(self):
        return self.car.esp.core.push

    def close(self):
        if self.car:
            self.car.running = False
        self.process.kill()
        self.process.wait()


def parked_angle(run):
    for target in (10, -10, 0):
        run.on("angle", angle=target)
        took = run.until(lambda s: abs(s["angle"] - target) < 1, 8)
        time.sleep(1.5)
        assert abs(run.car.angle - target) < 1.2, run.car.angle
        print(f"    {target:+d} degrees after {took:.1f} s, then stayed at {run.car.angle:+.1f}")


def parked_push_direction(run):
    for push in (1.5, -1.5):
        run.on("push", push=push)
        run.until(lambda s: abs(s["push"] - push) < 0.01)
        time.sleep(0.5)
        assert run.car.angle * push > 0


def parked_program_killed(run):
    run.on("push", push=3.0)
    run.until(lambda s: s["push"] == 3.0)
    run.process.kill()
    start = time.monotonic()
    while run.push() > 0:
        assert time.monotonic() - start < 1, "the push stayed on"
        time.sleep(0.002)
    print(f"    the push was gone after {1000 * (time.monotonic() - start):.0f} ms")
    assert run.car.esp.core.relays, "the driver's push should still pass through"


def parked_program_frozen(run):
    run.on("push", push=3.0)
    run.until(lambda s: s["push"] == 3.0)
    run.process.send_signal(19)
    time.sleep(0.6)
    assert run.push() == 0 and run.car.esp.core.relays
    run.process.send_signal(18)
    time.sleep(0.5)
    assert run.process.poll() is None


def parked_car_goes_silent(run):
    run.on("push", push=3.0)
    run.until(lambda s: s["push"] == 3.0)
    run.car.can_silent = True
    took = run.until(lambda s: s["mode"] == "pass" and s["push"] == 0)
    print(f"    the push was gone after {took:.2f} s")
    run.car.can_silent = False
    time.sleep(1)
    assert run.state()["mode"] == "pass", "it must not come back by itself"


def parked_damaged_car_message(run):
    run.on("push", push=1.0)
    run.until(lambda s: s["push"] == 1.0)
    write(run.car.can_port, b"72B\r")
    run.until(lambda s: s["can_garbled"] == 1)
    time.sleep(0.3)
    state = run.state()
    assert state["push"] == 1.0 and not state["error"] and not state["missing"], state["error"]


def parked_steering_warning(run):
    run.on("push", push=1.0)
    run.until(lambda s: s["push"] == 1.0)
    run.car.replace["394"] = bytes([0x33, 0])
    run.until(lambda s: s["mode"] == "off" and s["esp"] == "off", 2)
    assert "steering fault" in run.state()["why"]


def parked_esp_crash_and_hang(run):
    for how in ("crash", "hang"):
        run.on("push", push=1.0)
        run.until(lambda s: s["push"] == 1.0)
        run.set(**{"break": how})
        run.until(lambda s: s["mode"] == "off")
        time.sleep(0.5)
        assert not run.car.esp.core.relays and "restarted" in run.state()["why"], run.state()["why"]


def parked_esp_dead(run):
    run.on("pass")
    run.car.esp_dead = True
    run.until(lambda s: s["mode"] == "off" and "does not answer" in s["why"], 2)


def parked_esp_unplugged(run):
    run.on("push", push=1.0)
    run.until(lambda s: s["push"] == 1.0)
    run.car.unplug_esp()
    took = run.until(lambda s: s["error"], 2)
    assert "Input/output error" in run.state()["error"], run.state()["error"]
    time.sleep(0.5)
    assert run.car.can_closed, "the CAN adapter stayed open"
    print(f"    the error showed after {took:.2f} s")


def parked_sensor_wire_opens(run):
    run.on("push", push=1.0)
    run.until(lambda s: s["push"] == 1.0)
    run.car.sensor_broken = True
    run.until(lambda s: s["mode"] == "off")
    assert not run.car.esp.core.relays and "add up" in run.state()["why"]
    assert any("jumped by" in text for _, text in run.state()["events"]) and run.state()["readings_lost"] == 0


def parked_garbled_answers(run):
    run.car.garble = 0.05
    run.on("push", push=3.0)
    run.until(lambda s: s["push"] == 3.0)
    low = 3.0
    end = time.monotonic() + 5
    while time.monotonic() < end:
        low = min(low, run.push())
        time.sleep(0.002)
    state = run.state()
    print(f"    {state['garbled']} answers garbled, the push never fell below {low:.2f} Nm")
    assert low > 2.99 and state["garbled"] > 3


def parked_old_answers_come_again(run):
    run.on("push", push=1.0)
    run.until(lambda s: s["push"] == 1.0)
    run.car.hands = -1.2
    run.until(lambda s: s["hands"] < -1.1)
    for number in (3, 99999):   # from earlier in this run, and from a longer one before it
        write(run.car.esp_port, esp_core.signed_line(f"{number} 3 off 0 0 1748 1766 204 206 1000 5 1"))
    run.until(lambda s: s["repeated"] == 2)
    state = run.state()
    assert state["mode"] == "push" and state["hands"] < -1.1 and not any("restarted" in text for _, text in state["events"])


def parked_pause_in_the_program(run):
    run.on("angle", angle=10)
    time.sleep(0.25)
    run.process.send_signal(19)
    time.sleep(0.4)
    run.process.send_signal(18)
    most, end = 0.0, time.monotonic() + 2
    while time.monotonic() < end:
        most = max(most, run.state()["target"])
        time.sleep(0.01)
    print(f"    after a pause of 0.4 s, the target went to {most:.1f} degrees at most, wanted 10")
    assert 9.9 < most < 10.6


def parked_holding_the_wheel(run):
    run.car.hands = 1.5
    run.until(lambda s: s["hands"] > 1.4)
    run.set(mode="pass")
    run.until(lambda s: "let go" in s["why"])
    assert run.state()["mode"] == "off"


def parked_driver_takes_over(run):
    run.on("angle", angle=10, hands="fade")
    run.until(lambda s: s["angle"] > 9, 8)
    run.car.hands = -3.0
    run.until(lambda s: s["state"] == "driver" and s["push"] == 0, 1)
    time.sleep(0.5)
    run.car.hands = 0.0
    run.until(lambda s: s["state"] == "steering" and s["angle"] > 9, 8)
    run.set(hands="stop")
    run.car.hands = -3.0
    run.until(lambda s: s["mode"] == "pass" and "took over" in s["why"], 1)


def driving_follows_the_lane(run):
    run.on("lane", hands="fade", brake="keep")
    run.until(lambda s: s["state"] == "steering", 10)
    errors, wanted = [], []
    end = time.monotonic() + 12
    while time.monotonic() < end:
        s = run.state()
        if s["share"] == 1 and s["wanted"] is not None:   # not in the first second, while the push grows
            errors.append(abs(s["angle"] - s["target"]))
            wanted.append(s["wanted"])
        time.sleep(0.05)
    errors.sort()
    print(f"    wanted {min(wanted):+.1f} to {max(wanted):+.1f} degrees, the wheel was within {errors[len(errors) // 2]:.2f} of it half of the time and {errors[int(len(errors) * 0.95)]:.2f} 95% of it, lane {s['picture']['rate']} times/s and {1000 * s['picture']['delay']:.0f} ms late")
    assert len(errors) > 150 and errors[int(len(errors) * 0.95)] < 2


def driving_switches_to_our_network(run):
    run.on("lane", hands="fade", brake="keep")
    run.until(lambda s: s["state"] == "steering" and s["picture"]["model"] == "openpilot", 10)
    try:
        run.post("/model", model="ours")
        raise AssertionError("it switched while following the lane")
    except urllib.error.HTTPError as error:
        assert error.code == 409
    run.set(mode="pass")
    run.until(lambda s: s["state"] == "pass")
    run.post("/model", model="ours")
    run.until(lambda s: s["picture"]["model"] == "ours")
    run.on("lane")
    took = run.until(lambda s: s["state"] == "steering" and s["picture"]["state"] == "both", 10)
    print(f"    our network steered after {took:.1f} s, {run.state()['picture']['rate']} times/s")


def driving_pauses(run):
    run.on("lane", hands="fade", brake="pause")
    run.until(lambda s: s["state"] == "steering", 10)
    for msg_id, data, back, why in (("614", "0000001000000000", "0000003000000000", "blinker"), ("224", "2000000000000000", "0000000000000000", "brake")):
        run.car.say(msg_id, bytes.fromhex(data))
        run.until(lambda s: s["state"] == "waiting" and s["why"] == why and s["push"] == 0, 3)
        run.car.say(msg_id, bytes.fromhex(back))
        run.until(lambda s: s["state"] == "steering", 10)


def driving_cruise_starts_and_ends_it(run):
    main_only, holding = bytes.fromhex("00100000000000"), bytes.fromhex("00120000000000")
    run.on("pass")
    run.car.say("399", main_only)
    time.sleep(1)
    assert run.state()["mode"] == "pass", "the main switch alone must not start it"
    for ending in (main_only, bytes(7)):   # CANCEL or the brake, and the main switch
        run.car.say("399", holding)
        run.until(lambda s: s["mode"] == "lane" and s["state"] == "steering", 10)
        run.car.say("399", ending)
        run.until(lambda s: s["mode"] == "pass" and s["push"] == 0, 1)
    run.set(mode="off")
    run.until(lambda s: s["esp"] == "off")
    run.car.say("399", holding)
    run.until(lambda s: s["cruise"])
    time.sleep(1)
    assert run.state()["mode"] == "off" and not run.car.esp.core.relays, "Off must stay off"


def driving_camera_dies(run):
    run.on("lane", hands="fade", brake="keep")
    run.until(lambda s: s["state"] == "steering", 10)
    subprocess.run(["pkill", "-P", str(run.process.pid), "-x", "ffmpeg"], check=True)
    run.until(lambda s: "the camera stopped" in s["error"], 3)
    time.sleep(0.5)
    assert run.push() == 0 and run.car.esp.core.relays


def driving_camera_freezes(run):
    run.on("lane", hands="fade", brake="keep")
    run.until(lambda s: s["state"] == "steering", 10)
    subprocess.run(["pkill", "-STOP", "-P", str(run.process.pid), "-x", "ffmpeg"], check=True)
    run.until(lambda s: s["state"] == "waiting", 2)
    start, pushes = time.monotonic(), []
    while not pushes or pushes[-1] != 0:
        assert time.monotonic() - start < 2, "the push stayed on"
        pushes.append(run.push())
        time.sleep(0.02)
    assert max(abs(a - b) for a, b in zip(pushes, pushes[1:])) < 0.3, "it should fade"
    print(f"    the push faded from {pushes[0]:+.2f} Nm to 0 in {time.monotonic() - start:.2f} s after it noticed")
    subprocess.run(["pkill", "-CONT", "-P", str(run.process.pid), "-x", "ffmpeg"], check=True)


def stopped_sees_the_lane(run):
    """At a red light: the car stands still, and the camera sees a clear lane."""
    run.until(lambda s: s["picture"] and s["picture"]["state"] == "both", 10)
    time.sleep(2)
    state = run.state()
    assert state["speed"] == 0 and state["picture"]["steer"] is not None and not state["error"], state["error"]
    print(f"    standing still with a lane in view, it wants {state['picture']['steer']:+.1f} degrees and keeps running")


def replay_scrubs(run):
    run.on("lane", hands="fade", brake="keep")
    run.until(lambda s: s["state"] == "steering", 10)
    run.post("/video", at=485.0, paused=True)
    number = run.state()["picture"]["number"]
    took = run.until(lambda s: s["picture"]["number"] > number + 5 and s["source"]["position"] == 485.0 and s["picture"]["state"] == "both" and s["state"] == "steering", 5)
    time.sleep(2)
    before = run.state()
    time.sleep(2)
    after = run.state()
    assert after["state"] == "steering" and not after["missing"] and after["source"]["position"] == 485.0, after["why"]
    assert after["speed"] == before["speed"] > 10 and abs(after["wanted"] - before["wanted"]) < 0.3
    print(f"    moved and found the lane after {took:.1f} s. Paused, it kept steering at {after['angle']:+.1f} degrees, wanted {after['wanted']:+.1f}")
    run.post("/video", at=100.0)
    run.until(lambda s: s["source"]["position"] == 100.0 and s["speed"] != after["speed"])
    run.post("/video", paused=False)
    run.until(lambda s: s["source"]["position"] > 101.5, 4)
    parts = run.state()["source"]["parts"]
    for (_, end), (start, _) in zip(parts, parts[1:] + parts[:1]):   # it skips what is left out, and starts again after the last part
        run.post("/video", at=end - 1)
        run.until(lambda s: start <= s["source"]["position"] < start + 2 and not s["missing"], 5)
    run.post("/video", at=parts[0][1] + 5)
    run.until(lambda s: parts[1][0] <= s["source"]["position"] < parts[1][0] + 2)


def replay_switches_source(run):
    run.on("push", push=1.0)
    run.post("/source", test="")
    run.until(lambda s: s.get("source", {}).get("test") == "" and "/nowhere" in s["error"], 20)
    run.post("/source", test="drive_2026-12-22_09-54-51")   # without the car's messages
    took = run.until(lambda s: s.get("source", {}).get("test") == "drive_2026-12-22_09-54-51" and s.get("picture"), 20)
    run.until(lambda s: s["mode"] == "off" and s["speed"] > 26 and not s["missing"] and not s["error"])
    run.post("/video", at=1000.0)
    time.sleep(1)
    assert not run.state()["missing"] and run.state()["speed"] > 26
    print(f"    the other drive ran after {took:.1f} s")


def try_one(name, port):
    run = Running(name.split("_")[0], port)
    try:
        TESTS[name](run)
        return True
    except AssertionError as error:
        print("FAIL", name, error)
        return False
    finally:
        run.close()


TESTS = {name: test for name, test in list(globals().items()) if name.startswith(("parked_", "driving_", "stopped_", "replay_"))}

if __name__ == "__main__":
    if len(sys.argv) == 2:   # one test, in this process. The port is free as long as every test has its own
        name = sys.argv[1]
        ok = try_one(name, 7500 + list(TESTS).index(name))
        print("ok  " if ok else "FAIL", name)
        sys.exit(not ok)
    names = sys.argv[1:] or list(TESTS)
    # Each in its own process. Only two with video at a time, because each of those runs the network
    with ThreadPoolExecutor(8) as quick, ThreadPoolExecutor(2) as heavy:
        runs = [(quick if name.startswith("parked_") else heavy).submit(subprocess.run, [sys.executable, __file__, name], capture_output=True, text=True) for name in names]
        results = [r.result() for r in runs]
    for r in results:
        print(r.stdout + r.stderr, end="")
    sys.exit(sum(r.returncode != 0 for r in results))
