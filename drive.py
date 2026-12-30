"""Lane keeping, live: camera, lane, wheel angle, push, and the dashboard. Run on Gale: python drive.py, then open http://localhost:7441

THIS CAN MOVE THE STEERING WHEEL, but only after it was switched on: on the dashboard, or with the cruise control main switch. Switching cruise on starts lane keeping, switching it off ends it.
It only listens on the car's bus.

    python drive.py                  everything
    python drive.py --only camera    camera and lane alone, for aiming the camera or trying it at the desk (--only camera,car also shows the car)
    python drive.py --no-record      without writing files

Everything is in this one process on purpose: when any of it stops, the ESP gets no more commands, and drops the push by itself within 0.3 s. The driver's push still passes through.
An error in any part ends the push and stays on the dashboard until "Start again" is pressed. Ctrl+C switches the relays off and ends it.

Threads: the main one reads the car and the ESP and decides, 50 times a second (pilot.py). One reads the camera, one finds the lane, and the dashboard has its own.

It writes to data/:
    drive_DATE.mkv             the camera's own pictures
    can_DATE.log               every message from the car, as canlog.py writes them
    drive_DATE.control.csv     one line per decision, 50 per second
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

import lanes
import steer
import track
from can_adapter import Adapter
from car import Car
from esp_link import RESETS, Esp
from pilot import Pilot

HERE = Path(__file__).parent
DATA = HERE / "data"
PORT = 7441
PERIOD = 0.02
MOST_LANE_AGE = 0.4   # seconds since the camera took the picture that the wanted angle comes from. Usual is about 0.1
ROWS = np.array([round(lanes.VIEW[1] + a * lanes.VIEW[3]) for a in lanes.ROW_ANCHORS[::2]], float)
SOUNDS = {"steering": (660, 880), "stopped": (660, 440), "error": (330, 330, 330)}


class Shared:
    """What the threads tell each other. Each value is replaced as a whole, so that none is ever half written."""
    picture = (0, 0.0, b"")   # number, when it arrived, jpeg
    seen = {}                 # what the lane thread found in its last picture
    state = {}                # what the main thread shows on the dashboard
    speed = steer.SPEED       # m/s
    error = ""
    news = threading.Condition()          # a new picture, or a new lane
    requests = collections.deque()        # from the dashboard
    offset = steer.USUAL_OFFSET
    camera = None             # the ffmpeg process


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

def camera_command(args, name):
    if args.video:
        return ["ffmpeg", "-hide_banner", "-loglevel", "error", "-re", "-ss", str(args.at), "-i", args.video, "-c", "copy", "-f", "mpjpeg", "-"]
    cameras = list(Path("/dev/v4l/by-id").glob("*1080P_Pro_Stream*index0"))
    assert cameras, "camera not found: check the USB cable"
    for control in ("focus_automatic_continuous=0", "focus_absolute=0,exposure_dynamic_framerate=0"):
        subprocess.run(["v4l2-ctl", "-d", cameras[0], "-c", control], check=True)
    command = ["ffmpeg", "-hide_banner", "-loglevel", "error", "-use_wallclock_as_timestamps", "1", "-f", "v4l2", "-input_format", "mjpeg", "-framerate", "30", "-video_size", "1280x720", "-i", str(cameras[0]), "-c", "copy", "-flush_packets", "1", "-f", "mpjpeg", "-"]
    if args.record:
        command = ["systemd-inhibit", "--what=idle", "--who=drive.py", "--why=recording", *command, "-c", "copy", str(DATA / f"drive_{name}.mkv")]
    return command


def watch_camera(command):
    shared.camera = subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, start_new_session=True)
    stream = shared.camera.stdout
    number = 0
    while line := stream.readline():
        if not line.lower().startswith(b"content-length:"):
            continue
        size = int(line.split(b":")[1])
        while stream.readline().strip():
            pass
        jpeg = stream.read(size)
        number += 1
        with shared.news:
            shared.picture = (number, time.time(), jpeg)
            shared.news.notify_all()
    raise RuntimeError("the camera stopped")


def stop_camera():
    """End the recording properly, and let go of the camera."""
    if shared.camera and shared.camera.poll() is None:
        os.killpg(shared.camera.pid, signal.SIGINT)
        shared.camera.wait(5)


def find_lanes(shift, log):
    detect = lanes.load_for_laptop()
    tracker, controller = track.Tracker(), steer.Controller()
    done, times = 0, collections.deque(maxlen=30)
    while True:
        with shared.news:
            shared.news.wait_for(lambda: shared.picture[0] > done)
            done, taken, jpeg = shared.picture
        frame = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
        assert frame is not None and frame.shape == (720, 1280, 3), "the camera sent a broken picture"
        found = detect(lanes.move(frame, shift))
        state, reason = tracker.update(taken, ROWS, *(found[side][0][::2] for side in ("left", "right")))
        controller.offset = shared.offset
        steering = controller.update(taken, tracker.lane, shared.speed)   # tracker.lane bridges single bad pictures
        times.append(time.time())
        seen = {
            "number": done, "t": taken, "shift": shift, "state": state, "reason": reason, "brightness": round(float(frame[::8, ::8].mean()), 1),
            "left_conf": round(found["left"][1], 3), "right_conf": round(found["right"][1], 3),
            **track.describe(tracker.lane, ROWS),
            "steer": None if steering is None else round(steering[0], 2), "aim": None if steering is None else [round(float(v), 1) for v in steering[1]], "ahead": round(float(controller.center), 1),
            "delay": round(time.time() - taken, 3), "rate": round((len(times) - 1) / (times[-1] - times[0]), 1) if len(times) > 1 else 0,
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
                self.reply(json.dumps(shared.state | {"error": shared.error}).encode(), "application/json")
            elif path == "/picture.jpg":   # the newest one after number `query`. It waits up to a second for it
                with shared.news:
                    shared.news.wait_for(lambda: shared.picture[0] > int(query or 0), timeout=1)
                    number, _, jpeg = shared.picture
                self.reply(jpeg, "image/jpeg", 200 if jpeg else 503, X_Number=str(number))
            else:
                self.send_error(404)
        except (BrokenPipeError, ConnectionResetError):   # the browser went away
            self.close_connection = True

    def do_POST(self):
        body = self.rfile.read(int(self.headers["Content-Length"]))
        if self.headers["Content-Type"] != "application/json":   # a page from elsewhere can't send this type without asking first
            return self.send_error(415)
        if self.path == "/again":
            self.reply(b"{}", "application/json")
            stop_camera()
            os.execv(sys.executable, [sys.executable, *sys.argv])
        shared.requests.append(json.loads(body))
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

def control(args, parts, name):
    car = Car()
    esp = adapter = None
    events = collections.deque(maxlen=30)
    log = can_log = None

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
        say(f"ESP: {esp.status.mode}, last start: {RESETS.get(esp.status.reset, esp.status.reset)}")
    pilot = Pilot("pass" if esp and esp.status.mode == "pass" else "off")
    if args.record:
        log = csv.writer(open(DATA / f"drive_{name}.control.csv", "w", buffering=1 << 14))
        log.writerow("time mode state share wanted target angle speed asked push hands seen assist esp black white red green slowest brake blinker gear lane_age".split())
    before, last_state, cruise, uptime = time.monotonic(), pilot.state, None, 0
    next_tick, longest, shown = before, 0.0, 0.0
    try:
        while True:
            next_tick = max(next_tick + PERIOD, time.monotonic())
            time.sleep(max(0, next_tick - time.monotonic()))
            now, clock = time.monotonic(), time.time()
            dt, before = now - before, now
            longest = max(longest * 0.99, dt)
            if shared.error:
                return
            if adapter:
                for msg_id, data in adapter.read(0):
                    car.update(msg_id, bytes.fromhex(data), now)
                    if can_log:
                        can_log.write(f"{clock:.4f} {msg_id} {data}\n")
                if "0B4" in car.data:
                    shared.speed = car.speed
            seen = shared.seen
            age = clock - seen["t"] if seen else 1e9
            wanted = -seen["steer"] if seen and seen["steer"] is not None and age < MOST_LANE_AGE else None   # steer.py counts right as positive

            if esp:
                for status in esp.read(now):
                    if status.uptime < uptime:
                        say(f"the ESP restarted: {RESETS.get(status.reset, status.reset)}")
                    uptime = status.uptime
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
                    if "offset" in request:
                        shared.offset = min(0.9, max(-0.9, float(request.pop("offset"))))
                    pilot.set(**request)
                if cruise is not None and "399" in car.data and car.cruise != cruise:
                    say(f"cruise switch {'on' if car.cruise else 'off'}")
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

            s = esp.status if esp else None
            has = {i for i in car.data} if adapter else set()
            row = {
                "time": clock, "mode": pilot.mode, "state": pilot.state, "share": round(pilot.share, 2),
                "wanted": None if wanted is None else round(wanted, 2), "target": round(pilot.wheel.target, 2),
                "angle": round(car.angle, 1) if "025" in has else None, "speed": round(car.speed, 2) if "0B4" in has else None,
                "asked": round(pilot.push, 3), "push": s and s.push, "hands": s and s.hands,
                "seen": car.seen_torque if "260" in has else None, "assist": car.assist if "260" in has else None,
                "esp": s and s.mode, "black": s and s.black, "white": s and s.white, "red": s and s.red, "green": s and s.green, "slowest": s and s.slowest,
                "brake": car.brake if "224" in has else None, "blinker": car.blinker if adapter else None, "gear": car.gear if "3BC" in has else None,
                "lane_age": round(age, 3) if seen else None,
            }
            if log:
                log.writerow(row.values())
            if now - shown > 0.045:   # the dashboard asks about 20 times a second
                shown = now
                shared.state = row | {
                    "name": name if args.record else "", "parts": parts, "why": pilot.why, "settings": pilot.settings | {"offset": shared.offset}, "most": round(float(steer.most_angle(shared.speed)), 1),
                    "picture": seen, "rows": ROWS.tolist(), "shift": args.shift, "steering": {"horizon": track.HORIZON, "focal": track.FOCAL, "height": track.HEIGHT, "distance": steer.LOOK_AHEAD * shared.speed, "degrees_per_curvature": float(steer.wheel_angle(1, shared.speed))},
                    "missing": car.missing(now) if adapter else [], "warning": car.warning if "394" in has else None, "cruise": car.cruise if adapter else None,
                    "longest": round(longest * 1000), "lost": esp.sent - esp.answered - 1 if esp else None, "garbled": esp.garbled if esp else None, "events": list(events),
                }
    finally:
        if esp:
            esp.send("on", 0.0) if shared.error else esp.send("off")
            esp.port.flush()
        if adapter:
            adapter.close()


if __name__ == "__main__":
    os.chdir(HERE)
    ap = argparse.ArgumentParser()
    ap.add_argument("--only", default="camera,car,esp", help="which of camera, car and esp to use")
    ap.add_argument("--no-record", dest="record", action="store_false")
    ap.add_argument("--quiet", action="store_true", help="no sounds")
    ap.add_argument("--video", help="a recorded drive in place of the camera")
    ap.add_argument("--at", type=float, default=0, help="where to start in that drive, in seconds")
    ap.add_argument("--esp", help="serial port of the ESP, found by itself otherwise")
    ap.add_argument("--can", help="serial port of the CAN adapter, found by itself otherwise")
    ap.add_argument("--aim", default="camera_aim.json", help="where the camera points, from calibrate.py")
    ap.add_argument("--port", type=int, default=PORT, help="of the dashboard")
    args = ap.parse_args()
    parts = args.only.split(",")
    assert set(parts) <= {"camera", "car", "esp"} and ("esp" not in parts or "car" in parts), "esp needs car"
    aim = json.loads(Path(args.aim).read_text())   # from calibrate.py
    args.shift, shared.offset = aim["shift"], aim["offset"]
    name = time.strftime("%Y-%m-%d_%H-%M-%S")
    make_sounds()
    serve(args.port)
    try:
        if "camera" in parts:
            lane_log = open(DATA / f"drive_{name}.lanes.jsonl", "w") if args.record else None
            command = camera_command(args, name)
            guarded(lambda: watch_camera(command))
            guarded(lambda: find_lanes(args.shift, lane_log))
        control(args, parts, name)
    except KeyboardInterrupt:
        stop_camera()
        sys.exit("ended, relays off")
    except Exception:
        shared.error = shared.error or traceback.format_exc()
    print(shared.error, flush=True)
    play("error", args)
    while True:   # keep the dashboard up, with the error on it
        time.sleep(1)
