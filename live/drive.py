"""Lane keeping, live: camera, openpilot's driving model, wheel angle, push, and the dashboard. Run on Gale: python live/drive.py, then open http://localhost:7441

THIS CAN MOVE THE STEERING WHEEL, but only after it was switched on: on the dashboard, or by setting a cruise control speed. Lane keeping starts when cruise control starts to hold a speed (SET or RESUME), and ends when that ends (CANCEL, the brake or the main switch).
It only listens on the car's bus.

    python live/drive.py                  everything
    python live/drive.py --only camera    camera and lane alone, for aiming the camera or trying it at the desk (--only camera,car also shows the car)
    python live/drive.py --no-record      without writing files
    python live/drive.py --test DRIVE     plays data/DRIVE.mkv in place of the camera, with a pretend car and ESP (fake_car.py). Nothing real is connected and nothing is written. --at 440 starts there, in seconds

The dashboard can switch between the last one and the real car. That switches the relays off and starts this program again.

Everything is in this one process on purpose: when any of it stops, the ESP gets no more commands, and drops the push by itself within 0.4 s. The driver's push still passes through.
An error in any part ends the push and stays on the dashboard until "Start again" is pressed. Ctrl+C switches the relays off and ends it.

Threads: the main one reads the car and the ESP and decides, 50 times a second (pilot.py). One reads the camera, one looks at the road, and the dashboard has its own.

It writes to data/:
    drive_DATE.mkv             the camera's own pictures, unless that is switched off on the dashboard. About 31 GB per hour, and the rest together 0.3 GB
    can_DATE.log               every message from the car, as canlog.py writes them
    drive_DATE.control.csv     one line per decision, 50 per second
    drive_DATE.settings.jsonl  the version of the code and the settings of wheel.py, at the start and after each change. tools/bench.py replays the tests with them
    drive_DATE.sensor.txt      every reading of the torque sensor, 1,000 per second, as the ESP sent them after the time when they arrived (esp_link.py reads them)
    learned.json               what it has learned about the wheel (wheel.py) and the place in the lane (steer.py). It goes on from there at the next start. Delete it to begin anew
    drive_DATE.lanes.jsonl     one line per picture that was looked at. finish.py turns these files into a run for viewer.py
"""
import argparse
import collections
import csv
import json
import os
import signal
import subprocess
import sys
import threading
import time
import traceback
import wave
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import cv2
import numpy as np

import comma
import lanes
import recordings
import steer
import track
import wheel
from can_adapter import Adapter
from car import Car
from esp_link import JUMP, RESETS, Esp
from pilot import Pilot
from recorder import unplugged

HERE = Path(__file__).parent
PROJECT = HERE.parent
DATA = PROJECT / "data"
PORT = 7441
PERIOD = 0.02
LEARNED = DATA / "learned.json"
NO_FILM = DATA / "no_film"   # while this file is there, drives are recorded without the camera's pictures. The dashboard makes and removes it
SAVE_EVERY = 5        # seconds
BEHIND_TIME = 20      # seconds over which it looks at how far off the wheel is
BEHIND = 1.5          # degrees off on average in that time: it says so. It was 0.4 in the first lane following. A guess
MOST_EMPTY = 30       # empty pictures in a row, about 1 second, before it gives up on the camera. Claude's guess
ROAD = np.s_[430:660:8, 200:1080:8]   # the part of the picture that should be well exposed
ROAD_BRIGHT, TOO_DARK, TOO_BRIGHT = 115, 40, 165   # brightness of that part: wanted, and where the camera's own exposure has gone wrong. In good daylight pictures of three drives it was 94 to 142, and facing the low sun 43 to 58 with both lines still found. Stuck, it was 28
LONG_EXPOSURE = 200   # in 0.1 ms. When the camera already exposes this long and the road is still dark, it is night, and that is right
CAR_LOG_AFTER = 20    # seconds for which the car's messages are still recorded after an error. A steering fault shows in 0x394 every 0.3 s
ADJUSTABLE = ("KP", "KI", "KD", "LEAD", "CLOSE", "MAX_RATE", "MAX_ACC")   # of wheel.py, while it runs
UNCLEAR = 1.0         # seconds after which it warns while steering: with our network without both lines, with openpilot's model unsure of both. Later it has to stop
MOST_LANE_AGE = 0.4   # seconds since the camera took the picture that the wanted angle comes from. Usual is about 0.1
ROWS = np.array([round(lanes.VIEW[1] + a * lanes.VIEW[3]) for a in lanes.ROW_ANCHORS[::2]], float)
SOUNDS = {"steering": (660, 880), "unclear": (550, 550), "stopped": (660, 440), "error": (330, 330, 330)}


class Shared:
    """What the threads tell each other. Each value is replaced as a whole, so that none is ever half written."""
    picture = (0, 0.0, b"", 0)   # number, when it arrived (time.monotonic, because Gale's clock can jump when it gets a network), jpeg, number of the first picture since the recorded drive was last moved to another place
    model = "openpilot"       # which one looks at the road, or "ours"
    seen = {}                 # what it found in its last picture
    state = {}                # what the main thread shows on the dashboard
    speed = steer.SPEED       # m/s
    error = ""
    news = threading.Condition()          # a new picture, or a new lane
    requests = collections.deque()        # from the dashboard
    notes = collections.deque()           # from other threads, for the list of events
    offset = steer.USUAL_OFFSET
    camera = None             # the ffmpeg process
    again = None              # the options to start this program again with
    video = {"at": 0.0, "paused": False}   # what the dashboard asked of the recorded drive
    position = 0.0            # where the recorded drive is, in seconds
    pretend = None            # the fake_car.py process
    last_log = None           # the thread that records the car after an error


shared = Shared()


def guarded(work):
    """Run a thread's work, and make an error in it everyone's problem."""
    def run():
        try:
            work()
        except BaseException:
            shared.error = shared.error or traceback.format_exc()
            raise
    threading.Thread(target=run, daemon=True).start()


# ---- camera and lane

def find_camera():
    cameras = list(Path("/dev/v4l/by-id").glob("*1080P_Pro_Stream*index0"))
    assert cameras, "camera not found: check the USB cable"
    return cameras[0]


def camera_command(args, name):
    camera = find_camera()
    for control in ("focus_automatic_continuous=0", "focus_absolute=0,exposure_dynamic_framerate=0"):
        subprocess.run(["v4l2-ctl", "-d", camera, "-c", control], check=True)
    command = ["ffmpeg", "-hide_banner", "-loglevel", "error", "-use_wallclock_as_timestamps", "1", "-f", "v4l2", "-input_format", "mjpeg", "-framerate", "30", "-video_size", "1280x720", "-i", str(camera), "-c", "copy", "-flush_packets", "1", "-f", "mpjpeg", "-"]
    if args.film:
        command = ["systemd-inhibit", "--what=idle", "--who=drive.py", "--why=recording", *command, "-c", "copy", str(DATA / f"drive_{name}.mkv")]
    return command


def pictures(command):
    """The pictures that ffmpeg passes on. A picture that was damaged on the USB line arrives empty, and is left out."""
    empty = 0
    shared.camera = subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, start_new_session=True)
    stream = shared.camera.stdout
    while line := stream.readline():
        if not line.lower().startswith(b"content-length:"):
            continue
        size = int(line.split(b":")[1])
        while stream.readline().strip():
            pass
        jpeg = stream.read(size)
        if jpeg:
            empty = 0
            yield jpeg
        else:
            empty += 1
            print(time.strftime("%H:%M:%S"), "the camera sent an empty picture", flush=True)
            assert empty < MOST_EMPTY, f"the camera sent {empty} empty pictures in a row"


def show(jpeg, cut=0):
    with shared.news:
        shared.picture = (shared.picture[0] + 1, time.monotonic(), jpeg, cut)
        shared.news.notify_all()


def watch_camera(command):
    for jpeg in pictures(command):
        show(jpeg)
    raise RuntimeError("the camera stopped")


def play_video(path, parts):
    """Play these parts of a recorded drive in place of the camera, again from the start after the last one. Paused, the same picture keeps coming, so everything else goes on as if the car stayed in that moment."""
    while True:
        wish, first = shared.video, None
        for jpeg in pictures(["ffmpeg", "-hide_banner", "-loglevel", "error", "-readrate", "1", "-readrate_initial_burst", "0", "-ss", str(wish["at"]), "-i", path, "-c", "copy", "-f", "mpjpeg", "-"]):
            if shared.video is not wish:
                break
            if first is None:
                first, cut = time.time(), shared.picture[0] + 1
                if shared.pretend:
                    print(json.dumps(wish), file=shared.pretend.stdin, flush=True)
            shared.position = wish["at"] + time.time() - first
            show(jpeg, cut)
            if (following := recordings.playable(parts, shared.position)) != shared.position:
                shared.video = {"at": following, "paused": False}
            while wish["paused"] and shared.video is wish:
                time.sleep(0.04)
                show(jpeg, cut)
        else:
            if shared.camera.wait() != 0:
                raise RuntimeError("the camera stopped")
            assert first or wish["at"] > 0, f"no pictures in {path}"
            shared.video = {"at": parts[0][0], "paused": False}
        shared.camera.kill()
        shared.camera.wait()


def pretend(args):
    """Take a recorded drive in place of the camera, and a pretend car and ESP in place of the real ones."""
    video = DATA / f"{args.test}.mkv"
    args.video, args.aim, args.only, args.record, args.quiet = str(video), str(video.with_suffix(".aim.json")), "camera,car,esp", False, True
    shared.pretend = subprocess.Popen([sys.executable, HERE / "fake_car.py", args.video], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)   # it ends by itself when this program does
    ports = json.loads(shared.pretend.stdout.readline())
    args.esp, args.can = ports["esp"], ports["can"]


def stop_camera():
    """End the recording properly, and let go of the camera."""
    if shared.camera and shared.camera.poll() is None:
        os.killpg(shared.camera.pid, signal.SIGINT)
        shared.camera.wait(5)


class Ours:
    """The lane network with track.py and steer.py. look() gives what it found in one picture, for the log and the dashboard. Right is positive, and x and rows are for the moved picture."""
    name = "ours"

    def __init__(self, detect, shift, rows):
        self.detect, self.shift, self.rows = detect, shift, rows
        self.tracker, self.controller = track.Tracker(), steer.Controller()

    def wants(self, t):
        return True

    def look(self, t, frame, speed):
        found = self.detect(lanes.move(frame, self.shift))
        state, reason = self.tracker.update(t, self.rows, *(found[side][0][::2] for side in ("left", "right")))
        self.controller.offset = shared.offset
        steering = self.controller.update(t, self.tracker.lane, speed)   # tracker.lane bridges single bad pictures
        return {
            "state": state, "reason": reason, "left_conf": round(found["left"][1], 3), "right_conf": round(found["right"][1], 3),
            **track.describe(self.tracker.lane, self.rows),
            "raw": {side: [-1 if np.isnan(x) else round(float(x)) for x in found[side][0][::2]] for side in ("left", "right")}, "path": None,
            "problems": {side: steady.value for side, steady in self.tracker.problems.items()}, "unclear": None if self.tracker.lane is None else round(t - self.tracker.last_both, 2),   # seconds without both lines
            "steer": None if steering is None else round(steering[0], 2), "aim": None if steering is None else [round(float(v), 1) for v in steering[1]], "ahead": round(float(self.controller.center), 1),
            "aim_error": None,
        }


def better_exposure(road, exposure):
    """The exposure that should make the road as bright as wanted, or None when the camera's own is fine. The brightness goes with about the 0.7th power of the exposure (3 gave 46 and 26 gave 210, 2026-12-31)."""
    if TOO_DARK <= road <= TOO_BRIGHT or road < TOO_DARK and exposure >= LONG_EXPOSURE:
        return None
    return round(min(LONG_EXPOSURE, max(3, exposure * (ROAD_BRIGHT / max(road, 5)) ** (1 / 0.7))))


def watch_exposure():
    """The camera's automatic exposure sometimes stops at a wrong value, mostly its darkest, and stays there. This sets a better one and lets the camera go on from it. When that doesn't help, it waits longer each time."""
    camera, wrong_since, wait = find_camera(), None, 1.0
    while True:
        time.sleep(0.1)
        road = shared.seen.get("road")
        if road is None or TOO_DARK <= road <= TOO_BRIGHT:
            wrong_since, wait = None, 1.0
            continue
        wrong_since = wrong_since or time.monotonic()
        if time.monotonic() - wrong_since < wait / 2:
            continue
        asked = subprocess.run(["v4l2-ctl", "-d", camera, "-C", "exposure_time_absolute"], capture_output=True, text=True)
        words = asked.stdout.split()
        better = better_exposure(road, int(words[1])) if asked.returncode == 0 else None   # a control message can get lost on this USB line. Then it asks again later
        if better:
            done = [subprocess.run(["v4l2-ctl", "-d", camera, "-c", control], capture_output=True).returncode for control in ("auto_exposure=1", f"exposure_time_absolute={better}", "auto_exposure=3")]
            shared.notes.append(f"the road's brightness was {road:.0f}: exposure from {words[1]} to {better}{'' if not any(done) else ', but the camera did not take it'}")
        wrong_since, wait = time.monotonic(), min(60.0, wait * 2)


def look_at_road(shift, log):
    kinds, looker, last_cut = {"openpilot": (comma.Openpilot, comma.load_for_laptop()), "ours": (Ours, lanes.load_for_laptop())}, None, 0
    done, times = 0, collections.deque(maxlen=30)
    while True:
        with shared.news:
            shared.news.wait_for(lambda: shared.picture[0] > done)
            done, taken, jpeg, cut = shared.picture
        if looker is None or looker.name != shared.model or cut != last_cut:
            (kind, network), last_cut = kinds[shared.model], cut
            looker = kind(network, shift, ROWS)
        if not looker.wants(taken):
            continue
        frame = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
        assert frame is not None and frame.shape == (720, 1280, 3), "the camera sent a broken picture"
        found = looker.look(taken, frame, shared.speed)
        times.append(time.monotonic())
        seen = {
            "number": done, "t": time.time() - (time.monotonic() - taken), "taken": taken, "model": looker.name, "shift": shift, "brightness": round(float(frame[::8, ::8].mean()), 1), "road": round(float(frame[ROAD].mean()), 1), **found,
            "delay": round(time.monotonic() - taken, 3), "rate": round((len(times) - 1) / (times[-1] - times[0]), 1) if len(times) > 1 else 0,
        }
        if log:
            log.write(json.dumps(seen, separators=(",", ":")) + "\n")
        with shared.news:
            shared.seen = seen
            shared.news.notify_all()


# ---- dashboard

class Dashboard(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, *args):
        pass

    def reply(self, body, kind, code=200, **headers):
        self.send_response(code)
        for key, value in {"Content-Type": kind, "Cache-Control": "no-store", "Content-Length": str(len(body)), **headers}.items():
            self.send_header(key.replace("_", "-"), value)
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        path, _, query = self.path.partition("?")
        try:
            if path == "/":
                self.reply((HERE / "dashboard.html").read_bytes(), "text/html; charset=utf-8")
            elif path == "/state":
                self.reply(json.dumps(shared.state | {"error": shared.error, "model": shared.model, "film": not NO_FILM.exists(), "source": source | shared.video | {"position": round(shared.position, 2)}}).encode(), "application/json")
            elif path == "/picture.jpg":   # the newest one after number `query`. It waits up to a second for it
                with shared.news:
                    shared.news.wait_for(lambda: shared.picture[0] > int(query or 0), timeout=1)
                    number, _, jpeg, _ = shared.picture
                self.reply(jpeg, "image/jpeg", 200 if jpeg else 503, X_Number=str(number))
            else:
                self.send_error(404)
        except (BrokenPipeError, ConnectionResetError):   # the browser went away
            self.close_connection = True

    def do_POST(self):
        body = self.rfile.read(int(self.headers["Content-Length"]))
        if self.headers["Content-Type"] != "application/json":   # a page from elsewhere can't send this type without asking first
            return self.send_error(415)
        body = json.loads(body)
        if self.path == "/again":
            shared.again = sys.argv[1:]
        elif self.path == "/source":     # {"test": a drive's name, or "" for the real car}
            if not source["test"] and shared.state.get("mode") in ("lane", "angle", "push"):
                return self.send_error(409, "it is steering")
            assert body["test"] in ["", *(drive["name"] for drive in source["drives"])]
            shared.again = [*other_options, "--test", body["test"]]
        elif self.path == "/model":      # {"model": "openpilot" or "ours"}
            if shared.state.get("mode") == "lane":
                return self.send_error(409, "it is following the lane")
            assert body["model"] in ("openpilot", "ours")
            shared.model = body["model"]
        elif self.path == "/film":       # {"on": true or false}, from the next start
            NO_FILM.unlink(missing_ok=True) if body["on"] else NO_FILM.touch()
        elif self.path == "/video":      # {"at": seconds} or {"paused": true or false}
            wish = {"at": shared.position, "paused": shared.video["paused"]} | body
            wish["at"] = recordings.playable(source["parts"], wish["at"])
            shared.position = wish["at"]
            shared.video = wish
        else:
            shared.requests.append(body)
        self.reply(b"{}", "application/json")


def serve(port):
    addresses = ["127.0.0.1", subprocess.run(["tailscale", "ip", "-4"], capture_output=True, text=True, check=True).stdout.strip()]   # not on the local network
    ThreadingHTTPServer.allow_reuse_address = True
    for address in addresses:
        threading.Thread(target=ThreadingHTTPServer((address, port), Dashboard).serve_forever, daemon=True).start()
    print(f"dashboard on http://localhost:{port} and http://{addresses[1]}:{port}", flush=True)


# ---- sounds

def make_sounds():
    for name, notes in SOUNDS.items():
        t = np.arange(int(0.16 * 44100)) / 44100
        tone = np.concatenate([np.sin(2 * np.pi * f * t) * np.minimum(1, np.minimum(t, t[-1] - t) / 0.01) for f in notes])
        with wave.open(f"/tmp/drive_{name}.wav", "wb") as f:
            f.setnchannels(1)
            f.setsampwidth(2)
            f.setframerate(44100)
            f.writeframes((tone * 20000).astype("<i2").tobytes())


def play(name, args):
    if not args.quiet:
        subprocess.Popen(["pw-play", f"/tmp/drive_{name}.wav"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


# ---- the main loop

def log_car_after(adapter, can_log):
    """After an error, record for a while what the car makes of it."""
    end = time.monotonic() + CAR_LOG_AFTER
    while shared.again is None and time.monotonic() < end:
        can_log.writelines(f"{time.time():.4f} {msg_id} {data}\n" for msg_id, data in adapter.read(0.1))
        can_log.flush()
    adapter.close()


def control(args, parts, name):
    car = Car()
    esp = adapter = None
    events = collections.deque(maxlen=30)
    log = can_log = sensor_log = None

    def say(text):
        events.append([time.time(), text])
        print(time.strftime("%H:%M:%S"), text, flush=True)

    if "car" in parts:
        adapter = Adapter(args.can)
        adapter.open(listen_only=True)
        can_log = open(DATA / f"can_{name}.log", "w") if args.record else None
    if "esp" in parts:
        esp = Esp(args.esp)
        end = time.monotonic() + 5
        while esp.status is None:
            assert time.monotonic() < end, "the ESP does not answer. Does it run the program in firmware/esp?"
            esp.send("ask")
            time.sleep(0.1)
            esp.read(time.monotonic())
        sensor_log = open(DATA / f"drive_{name}.sensor.txt", "w") if args.record else None
        say(f"ESP: {esp.status.mode}, last start: {RESETS.get(esp.status.reset, esp.status.reset)}")
    settings = open(DATA / f"drive_{name}.settings.jsonl", "w", buffering=1) if args.record else None

    def note_settings():
        if settings:
            settings.write(json.dumps({"t": time.time(), "commit": commit} | {key: getattr(wheel, key) for key in ADJUSTABLE}) + "\n")

    def save_learned():
        new = LEARNED.with_suffix(".new")
        new.write_text(json.dumps({"wheel": pilot.wheel.learned.values(), "aim": round(place.aim, 3), "bend": round(place.bend, 4), "camera": args.shift}))
        new.replace(LEARNED)   # so that the file is never half written

    commit = subprocess.run(["git", "rev-parse", "HEAD"], capture_output=True, text=True, check=True).stdout.strip()
    note_settings()
    known = json.loads(LEARNED.read_text()) if args.record and LEARNED.exists() else {}
    if known and known["camera"] != args.shift:   # the camera was moved, and with it what is the middle
        known |= {"aim": shared.offset, "bend": 0.0}
    pilot = Pilot("pass" if esp and esp.status.mode == "pass" else "off", known.get("wheel"))
    place = steer.Place(known.get("aim", shared.offset), known.get("bend", 0.0))
    shared.offset = place.aim
    placed, saved, behind, behind_said = 0, time.monotonic(), 0.0, False
    if args.record:
        log = csv.writer(open(DATA / f"drive_{name}.control.csv", "w", buffering=1 << 14))
        log.writerow("time mode state share wanted target angle turning speed asked push hands seen assist esp black white red green slowest brake blinker gear lane_age spring friction pull aim bend".split())
    before, last_state, cruise, uptime = time.monotonic(), pilot.state, None, 0
    failed = False
    next_tick, longest, shown, warned, jumped = before, 0.0, 0.0, -1e9, -1e9
    try:
        while True:
            next_tick = max(next_tick + PERIOD, time.monotonic())
            time.sleep(max(0, next_tick - time.monotonic()))
            now, clock = time.monotonic(), time.time()
            dt, before = now - before, now
            longest = max(longest * 0.99, dt)
            if shared.error or shared.again is not None:
                failed = bool(shared.error)
                return
            while shared.notes:
                say(shared.notes.popleft())
            if adapter:
                for msg_id, data in adapter.read(0):
                    car.update(msg_id, bytes.fromhex(data), now)
                    if can_log:
                        can_log.write(f"{clock:.4f} {msg_id} {data}\n")
                if "0B4" in car.data:
                    shared.speed = car.speed
            seen = shared.seen
            age = now - seen["taken"] if seen else 1e9
            openpilot = bool(seen) and seen["model"] == "openpilot"
            if openpilot and seen["number"] != placed:
                placed = seen["number"]
                place.update(seen["taken"], seen, shared.speed, "program" if pilot.mode == "lane" and pilot.share == 1 else "driver" if pilot.mode == "pass" and not car.blinker else "")
                shared.offset = place.aim
            wanted = -seen["steer"] - (place.angle(shared.speed) if openpilot else 0) if seen and seen["steer"] is not None and age < MOST_LANE_AGE else None   # steer.py counts right as positive

            if esp:
                for status in esp.read(now):
                    if status.uptime < uptime:
                        say(f"the ESP restarted: {RESETS.get(status.reset, status.reset)}")
                    uptime = status.uptime
                lines, largest = esp.take_readings()
                if sensor_log:
                    sensor_log.writelines(f"{clock:.4f} {line}\n" for line in lines)
                if largest > JUMP:
                    if now - jumped > 1:
                        say(f"the torque sensor's signal jumped by {largest} mV within a millisecond")
                    jumped = now
                while shared.requests:
                    request = shared.requests.popleft()
                    if "mode" in request:
                        say(f"asked for: {request['mode']}")
                        pilot.request(request.pop("mode"), now)
                    if "break" in request:   # crash or hang the ESP on purpose, for the failure tests
                        say(f"breaking the ESP: {request['break']}")
                        assert request["break"] in ("crash", "hang")
                        esp.send(request.pop("break"))
                        continue
                    if "wheel" in request:   # try other settings of wheel.py, until this program starts again
                        for key, value in request.pop("wheel").items():
                            assert key in ADJUSTABLE and 0 <= value <= 100, (key, value)
                            setattr(wheel, key, value)
                            say(f"wheel.{key} = {value}")
                        note_settings()
                    if "offset" in request:
                        shared.offset = place.aim = min(steer.MOST_PLACE, max(-steer.MOST_PLACE, float(request.pop("offset"))))
                    pilot.set(**request)
                if cruise is not None and "399" in car.data and car.cruise != cruise:
                    say(f"cruise control {'holds a speed' if car.cruise else 'ended'}")
                    if car.cruise:
                        pilot.request("lane", now)
                    elif pilot.mode == "lane":
                        pilot.request("pass", now)
                cruise = car.cruise if "399" in car.data else None
                kind, push = pilot.tick(now, dt, car, esp.status, esp.seen, wanted)
                esp.send(kind, push)
                if pilot.state != last_state:
                    say(pilot.state + (f": {pilot.why}" if pilot.why else ""))
                    if "steering" in (pilot.state, last_state) and pilot.state != "driver" and last_state != "driver":
                        play("steering" if pilot.state == "steering" else "stopped", args)
                    last_state = pilot.state
                if pilot.mode == "lane" and pilot.share == 1:
                    behind += (abs(pilot.wheel.target - car.angle) - behind) * dt / BEHIND_TIME
                    if behind > BEHIND and not behind_said:
                        say(f"the wheel is {behind:.1f} degrees off on average: what it learned doesn't fit")
                    behind_said = behind > BEHIND
                if args.record and shared.speed > 5 and now - saved > SAVE_EVERY:
                    save_learned()
                    saved = now
                if pilot.mode == "lane" and pilot.state == "steering" and (seen["unclear"] or 0) > UNCLEAR:
                    if now - warned > 5:
                        say("the lines are unclear: " + (", ".join(f"{side} {problem}" for side, problem in seen["problems"].items() if problem) or "both"))
                        play("unclear", args)
                    warned = now

            s = esp.status if esp else None
            has = {i for i in car.data} if adapter else set()
            row = {
                "time": clock, "mode": pilot.mode, "state": pilot.state, "share": round(pilot.share, 2),
                "wanted": None if wanted is None else round(wanted, 2), "target": round(pilot.wheel.target, 2),
                "angle": round(car.angle, 1) if "025" in has else None, "turning": car.turning if "025" in has else None, "speed": round(car.speed, 2) if "0B4" in has else None,
                "asked": round(pilot.push, 3), "push": s and s.push, "hands": s and s.hands,
                "seen": car.seen_torque if "260" in has else None, "assist": car.assist if "260" in has else None,
                "esp": s and s.mode, "black": s and s.black, "white": s and s.white, "red": s and s.red, "green": s and s.green, "slowest": s and s.slowest,
                "brake": car.brake if "224" in has else None, "blinker": car.blinker if adapter else None, "gear": car.gear if "3BC" in has else None,
                "lane_age": round(age, 3) if seen else None,
                "spring": round(float(np.interp(shared.speed, wheel.LEARN_SPEEDS, pilot.wheel.learned.spring)), 4), "friction": round(pilot.wheel.learned.friction, 4), "pull": round(pilot.wheel.learned.pull, 4),
                "aim": round(place.aim, 3), "bend": round(place.bend, 4),
            }
            if log:
                log.writerow(row.values())
            if now - shown > 0.045:   # the dashboard asks about 20 times a second
                shown = now
                shared.state = row | {
                    "name": name if args.record else "", "filming": args.film, "parts": parts, "why": pilot.why, "settings": pilot.settings | {"offset": shared.offset}, "most": round(float(steer.most_angle(shared.speed)), 1), "behind": round(behind, 2),
                    "picture": seen, "rows": ROWS.tolist(), "shift": args.shift, "steering": {"horizon": track.HORIZON, "focal": track.FOCAL, "height": track.HEIGHT, "distance": steer.look_ahead(shared.speed), "degrees_per_curvature": float(steer.wheel_angle(1, shared.speed))},
                    "missing": car.missing(now) if adapter else [], "warning": car.warning if "394" in has else None, "cruise": car.cruise if adapter else None,
                    "longest": round(longest * 1000), "lost": esp.sent - esp.answered - 1 if esp else None, "garbled": esp.garbled if esp else None, "can_garbled": adapter.garbled if adapter else None, "readings_lost": esp.lost if esp else None, "events": list(events),
                }
    except Exception:
        failed = True
        raise
    finally:
        try:
            if esp:
                esp.send("on", 0.0) if shared.error else esp.send("off")
                esp.port.flush()
        finally:
            if adapter and failed and can_log:
                shared.last_log = threading.Thread(target=log_car_after, args=(adapter, can_log), daemon=True)   # in the background, so that the error sounds at once
                shared.last_log.start()
            elif adapter:
                adapter.close()


if __name__ == "__main__":
    os.chdir(PROJECT)
    what = argparse.ArgumentParser(add_help=False, allow_abbrev=False)
    what.add_argument("--test", default="", help="a recorded drive, like drive_2026-12-25_09-47-08, with a pretend car")
    what.add_argument("--at", type=float, default=0, help="where to start in that drive, in seconds")
    _, other_options = what.parse_known_args()
    ap = argparse.ArgumentParser(parents=[what], allow_abbrev=False)
    ap.add_argument("--only", default="camera,car,esp", help="which of camera, car and esp to use")
    ap.add_argument("--no-record", dest="record", action="store_false")
    ap.add_argument("--model", default="openpilot", choices=["openpilot", "ours"], help="what looks at the road: openpilot's driving model (comma.py) or our lane network. The dashboard can switch too")
    ap.add_argument("--quiet", action="store_true", help="no sounds")
    ap.add_argument("--video", help="a recording in place of the camera alone. test_drive.py uses it")
    ap.add_argument("--esp", help="serial port of the ESP, found by itself otherwise")
    ap.add_argument("--can", help="serial port of the CAN adapter, found by itself otherwise")
    ap.add_argument("--aim", default="live/camera_aim.json", help="where the camera points, from calibrate.py")
    ap.add_argument("--port", type=int, default=PORT, help="of the dashboard")
    args = ap.parse_args()
    source = {"test": args.test, "drives": recordings.drives()}
    if args.test:
        pretend(args)
        source |= {"length": recordings.length(args.video), "parts": recordings.parts(Path(args.video))}
        args.at = recordings.playable(source["parts"], args.at)
    args.film = args.record and not NO_FILM.exists()
    shared.video = {"at": args.at, "paused": False}
    parts = args.only.split(",")
    assert set(parts) <= {"camera", "car", "esp"} and ("esp" not in parts or "car" in parts), "esp needs car"
    aim = json.loads(Path(args.aim).read_text())   # from calibrate.py
    shared.model = args.model
    args.shift, shared.offset = aim["shift"], aim["offset"]
    name = time.strftime("%Y-%m-%d_%H-%M-%S")
    make_sounds()
    serve(args.port)
    try:
        if "camera" in parts:
            command = None if args.video else camera_command(args, name)
            lane_log = open(DATA / f"drive_{name}.lanes.jsonl", "w") if args.record else None
            if args.film:
                (DATA / f"drive_{name}.aim.json").write_text(Path(args.aim).read_text())   # for playing this drive later
            guarded(lambda: play_video(args.video, source.get("parts") or [[0, float("inf")]]) if args.video else watch_camera(command))
            guarded(lambda: look_at_road(args.shift, lane_log))
            if not args.video:
                guarded(watch_exposure)
        control(args, parts, name)
    except KeyboardInterrupt:
        stop_camera()
        sys.exit("ended, relays off")
    except Exception:
        shared.error = shared.error or traceback.format_exc()
    if shared.error:
        print(shared.error, flush=True)
        time.sleep(0 if shared.state.get("speed") else 0.5)   # the devices don't go away all at once
        if shared.state.get("speed") or not unplugged():   # not when somebody unplugged the parked car
            play("error", args)
    while shared.again is None:   # keep the dashboard up, with the error on it
        time.sleep(0.05)
    if shared.last_log:
        shared.last_log.join()
    stop_camera()
    os.execv(sys.executable, [sys.executable, sys.argv[0], *shared.again])
