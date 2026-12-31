"""Let openpilot's model and our network steer a simulated car through a recorded drive, and make a video of both side by side.

python video/simulate.py data/DRIVE.mkv START END        in seconds. Writes figures/simulated_DATE_START.mp4

Each picture is drawn again as the camera would see it from where the simulated car is. The programs are the live ones: Openpilot in comma.py and Ours in drive.py, then wheel.py with the limits
of steer.py and pilot.py, how fast the ESP lets the push change, and a wheel that turns as fitted to Ethan's driving (the model in wheel.py). When a program gives up or is 2 m off, Ethan takes over for 2 seconds.

How far to trust it:
- The road is taken as flat, so trees, signs and other cars get distorted, the more the further the car is from the real track.
- The real car's speed and turning come from openpilot's model, corrected by how much it was off against the car's log of 2026-12-25.
- The wheel is a model that explained about 80% of the torque. How strongly the car reacts to a push at speed was never measured.
"""
import argparse
import collections
import json
import subprocess
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).parent.parent / "live"))
import comma
import lanes
import steer
import track
from drive import ROWS, Ours, shared
from fake_car import MODEL_DAMPING, MODEL_FRICTION
from pilot import FADE, LANE_SPEEDS, MAX_PUSH
from wheel import HOLD, SPEEDS, Wheel

SPEED_SEEN, TURN_SEEN = 0.932, 1.035   # what openpilot's model says, divided by the truth
LATE = 0.1          # seconds from a picture to the moment that the push for it begins: 0.05 measured, and as much again for the car's motor, a guess
GROW, SHRINK = 15.0, 15.0   # Nm per second, as in core.c
STEP = 0.01         # seconds between two calculations of the wheel
TOO_FAR = 2.0       # meters
SIZE = (960, 660)
WHITE, DIM, GREEN, BLUE, RED, YELLOW, ORANGE = (228, 222, 216), (150, 140, 130), (120, 215, 95), (235, 150, 70), (90, 90, 255), (0, 220, 255), (60, 150, 255)


class SimulatedCar:
    """Where it is next to the real car's track, in meters to the right and radians turned right. The wheel is in degrees and the push in Nm, both positive to the left, as in wheel.py."""

    def __init__(self, looker, shift):
        self.looker, self.shift = looker, np.array(shift)
        self.view = comma.CAMERA @ comma.camera_from_road(shift)
        x, y = np.meshgrid(np.arange(0, 1284, 4.0), np.arange(0, 724, 4.0))
        self.rays = np.linalg.inv(self.view) @ np.stack([x.ravel(), y.ravel(), np.ones(x.size)])
        self.right = self.turned = self.angle = self.push = 0.0
        self.wheel = Wheel(MAX_PUSH)
        self.answers = collections.deque()   # what the program wanted, with when it takes effect
        self.wanted, self.share, self.found, self.steering, self.driver_until = None, 0.0, False, False, 0.0
        self.rows, self.returned = [], []

    def redraw(self, frame):
        """The picture from the simulated car. What is above the horizon only turns, and the ground also moves."""
        c, s = np.cos(self.turned), np.sin(self.turned)
        p = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]]) @ self.rays
        p[0] += self.right * np.maximum(self.rays[1], 0) / track.HEIGHT
        q = self.view @ p
        maps = [cv2.warpAffine((q[k] / q[2]).reshape(181, 321).astype(np.float32), np.float32([[4, 0, 0], [0, 4, 0]]), (1280, 720)) for k in (0, 1)]
        return cv2.remap(frame, *maps, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)

    def drive(self, t, frame, speed, real_curve, ready):
        """One step of 1 / RATE seconds."""
        self.frame = self.redraw(frame)
        self.seen = self.looker.look(t, self.frame, speed)
        self.answers.append((t + LATE, self.seen["steer"]))
        real_angle = -float(steer.wheel_angle(real_curve, speed))
        for i in range(round(1 / comma.RATE / STEP)):
            now = t + i * STEP
            while self.answers and self.answers[0][0] <= now:
                wanted = self.answers.popleft()[1]
                self.found = wanted is not None
                self.wanted = -wanted if self.found else self.wanted
            if not ready or now < self.driver_until or not LANE_SPEEDS[0] < speed < LANE_SPEEDS[1] or self.wanted is None:
                self.share = 0.0
            else:
                self.share = min(1.0, self.share + STEP) if self.found else max(0.0, self.share - STEP / FADE)
            if self.share == 0:
                if self.steering:
                    self.give_back(now, "gave up")
                self.steering, self.push, self.angle, self.turned, self.turning = False, 0.0, real_angle, 0.0, 0.0
                self.wheel.release(self.angle)
                self.right *= 1 - STEP / 0.7
                continue
            if not self.steering:   # the driver lets go with the push already there, which leaves out how it grows in the car
                self.steering, self.share, self.push = True, 1.0, float(np.interp(speed, SPEEDS, HOLD)) * self.angle
            most = steer.most_angle(speed)
            asked = self.wheel.push(float(np.clip(self.wanted, -most, most)), self.angle, self.turning, speed, STEP, self.share)
            rate = SHRINK if abs(asked) < abs(self.push) or asked * self.push < 0 else GROW
            self.push += float(np.clip(asked - self.push, -rate * STEP, rate * STEP))
            torque = self.push - float(np.interp(speed, SPEEDS, HOLD)) * self.angle
            self.turning = (torque - MODEL_FRICTION * float(np.sign(torque))) / MODEL_DAMPING if abs(torque) > MODEL_FRICTION else 0.0   # degrees per second
            self.angle += self.turning * STEP
            curve = -self.angle / float(steer.wheel_angle(1, speed))
            self.turned += (curve - real_curve) * speed * STEP
            self.right += np.sin(self.turned) * speed * STEP
            if abs(self.right) > TOO_FAR:
                self.give_back(now, "2 m off")
                self.steering = False
        self.rows.append((t, self.right, self.push, self.steering))

    def give_back(self, now, why):
        self.returned.append((round(now, 1), why, round(float(self.right), 1)))
        self.driver_until = now + 2

    def draw(self, t, speed):
        picture, color, seen = self.frame.copy(), GREEN if self.steering else BLUE, self.seen
        lines = {side: [(x, y) for x, y in zip(seen[side], ROWS) if x >= 0] for side in ("left", "right")}
        left, right = seen["path"] or lines.values()
        shape = [*left, *right[::-1]]
        if shape:
            filled = cv2.fillPoly(picture.copy(), [np.int32(np.array(shape) + self.shift)], color)
            picture = cv2.addWeighted(filled, 0.4, picture, 0.6, 0)
        for side, line in lines.items():
            if line:
                cv2.polylines(picture, [np.int32(np.array(line) + self.shift)], False, ORANGE if seen["problems"][side] else YELLOW, 2 if seen["problems"][side] else 5, cv2.LINE_AA)
        out = np.full((SIZE[1], SIZE[0], 3), (24, 20, 17), np.uint8)
        out[:540] = cv2.resize(picture, (960, 540))
        out[:40] = (24, 20, 17)
        text(out, self.looker.name, 14, 27, WHITE, 0.75, 2)
        text(out, "steering" if self.steering else "you are steering", 170, 27, color, 0.65, 2)
        text(out, f"push {abs(self.push):.1f} Nm", 400, 27, RED if abs(self.push) > MAX_PUSH - 0.05 else DIM)
        text(out, f"{int(t // 60)}:{t % 60:04.1f}   {speed * 2.237:.0f} mph", 760, 27)
        cv2.line(out, (30, 600), (930, 600), (70, 62, 55), 2)
        for m in range(-3, 4):
            x = 480 + 150 * m
            cv2.line(out, (x, 600 - (18 if m == 0 else 7)), (x, 600 + (18 if m == 0 else 7)), WHITE if m == 0 else (100, 90, 80), 2)
            text(out, f"{abs(m)} m" if m else "where you drove", x - (16 if m else 68), 630 if m else 642, DIM, 0.5)
        x, color = int(np.clip(480 + 150 * self.right, 30, 930)), RED if abs(self.right) > 0.7 else color
        cv2.circle(out, (x, 600), 13, color, -1, cv2.LINE_AA)
        text(out, f"{abs(self.right):.1f} m {'left' if self.right < 0 else 'right'}", min(840, max(20, x - 45)), 576, color, 0.6, 2)
        return out

    def report(self):
        t, right, push, steering = np.array(self.rows, float).T
        on = steering > 0
        off, push = np.abs(right[on]), np.abs(push[on])
        return f"{self.looker.name:9s} steered {on.sum() / comma.RATE:.0f} s, {np.median(off):.2f} m from Ethan's track (95%: {np.percentile(off, 95):.2f}, worst {off.max():.2f}), on average {right[on].mean():+.2f}. Push up to {push.max():.1f} Nm, at the limit {100 * (push > MAX_PUSH - 0.05).mean():.0f}% of the time. {self.returned or 'Never gave back'}"


def text(picture, words, x, y, color=DIM, size=0.62, weight=1):
    cv2.putText(picture, words, (x, y), cv2.FONT_HERSHEY_SIMPLEX, size, color, weight, cv2.LINE_AA)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("video", type=Path)
    ap.add_argument("start", type=float)
    ap.add_argument("end", type=float)
    args = ap.parse_args()
    aim = json.loads(args.video.with_suffix(".aim.json").read_text())
    shift, shared.offset = aim["shift"], aim["offset"]
    loaded, ours = comma.load_for_graphics_card(), lanes.load_model("res18")
    real = comma.Model(loaded, shift)   # sees the pictures as they are, for the real car's motion
    cars = [SimulatedCar(looker, shift) for looker in (comma.Openpilot(loaded, shift, ROWS), Ours(lambda frame: lanes.detect(ours, frame), shift, ROWS))]
    path = Path("figures") / f"simulated_{args.video.stem[6:]}_{args.start:.0f}.mp4"
    film = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "bgr24", "-s", f"{2 * SIZE[0]}x{SIZE[1]}", "-r", str(comma.RATE), "-i", "-", "-c:v", "h264_nvenc", "-cq", "25", "-pix_fmt", "yuv420p", "-movflags", "+faststart", path], stdin=subprocess.PIPE)
    video, pace = cv2.VideoCapture(str(args.video)), comma.Pace()
    video.set(cv2.CAP_PROP_POS_MSEC, args.start * 1000)
    speed = None
    while video.grab():
        t = video.get(cv2.CAP_PROP_POS_MSEC) / 1000
        if t > args.end:
            break
        if not pace.wants(t):
            continue
        frame = video.retrieve()[1]
        motion = real.step(frame)["motion"]
        now = max(0.1, float(motion[0]) / SPEED_SEEN)
        speed = now if speed is None else speed + 0.05 * (now - speed)   # evened out over a second, since single estimates are off by up to 10%
        for car in cars:
            car.drive(t, frame, speed, float(motion[5]) / TURN_SEEN / now, t > args.start + 4)
        film.stdin.write(np.hstack([car.draw(t, speed) for car in cars]).tobytes())
    film.stdin.close()
    film.wait()
    print(path, *(car.report() for car in cars), sep="\n")
