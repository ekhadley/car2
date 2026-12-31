"""Let the live programs steer a simulated car through a recorded drive, with openpilot's model, the learning in wheel.py and the place in steer.py: python scratch/simulate_learning.py START_VALUES AIM LEARNS

START_VALUES: "known" for START in wheel.py, "nothing" for zeros, "limit" for the most that it can learn. AIM: where to be, in meters right of the middle of the lane. LEARNS: 1 or 0.
The pictures are redrawn for where the simulated car is, as in video/simulate.py. The wheel is the model of tools/bench.py with the pull toward the center that the drive of 2026-12-31, 15:36 showed. Prints a line every 10 seconds.
"""
import json
import sys
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).parent.parent
sys.path[:0] = [str(ROOT / folder) for folder in ("live", "video", "tools")]
import bench
import comma
import steer
import wheel
from simulate import LATE, SPEED_SEEN, TURN_SEEN, SimulatedCar

VIDEO, BEGIN, END = ROOT / "data/drive_2026-12-25_09-47-08.mkv", 405, 500
SPRINGS = ([5, 10, 17, 25, 30], [0.02, 0.02, 0.04, 0.13, 0.16])
FRICTION, PULL = 0.2, 0.25


class Car(SimulatedCar):
    def __init__(self, looker, shift, start, aim, learns):
        super().__init__(looker, shift)
        self.wheel, self.place, self.learns = wheel.Wheel(3.0, start), steer.Place(aim), learns
        self.p, _, self.shake = json.loads(bench.MODEL.read_text())["models"][0]
        self.p = np.array(self.p)
        self.p[1] = FRICTION
        self.state, self.road, self.clock, self.log = (0.0,) * 6, 0.0, None, []

    def drive(self, t, frame, speed, real_curve, ready):
        self.seen = self.looker.look(t, self.redraw(frame), speed)
        if not ready or self.seen["steer"] is None:
            self.clock = t
            return
        if self.learns:
            self.place.update(t, self.seen, speed, "program")
        self.answers.append((t + LATE - 0.05, -self.seen["steer"] - self.place.angle(speed)))
        self.p[4] = np.interp(speed, *SPRINGS)
        share = float(np.interp(speed, wheel.HELP_SPEEDS, wheel.HELP))
        while self.clock < t + 1 / comma.RATE:
            self.clock += bench.DT
            while self.answers and self.answers[0][0] <= self.clock:
                self.wanted = self.answers.popleft()[1]
            if self.wanted is None:
                continue
            asked = self.wheel.push(self.wanted, round(self.state[0], 1), round(self.state[5]), speed, bench.DT)
            self.road = bench.next_shake(self.road, self.shake)
            self.state = bench.move(self.state, asked, self.p, PULL, self.road, wheel.ESP_RATE, share, wheel.PUSHES, bench.HELPS)
            curve = -self.state[0] / float(steer.wheel_angle(1, speed))
            self.turned += (curve - real_curve) * speed * bench.DT
            self.right += np.sin(self.turned) * speed * bench.DT
        self.log.append((t, self.seen["offset"], self.wanted, self.state[0], self.wheel.target))


if __name__ == "__main__":
    kind, aim, learns = sys.argv[1], float(sys.argv[2]), sys.argv[3] == "1"
    if not learns:
        wheel.LEARN_SPRING = wheel.LEARN_FRICTION = 0.0
        wheel.PULL_TIME = 1e9
    many = len(wheel.LEARN_SPEEDS)
    start = {"known": None, "nothing": {"spring": [0.0] * many, "friction": 0.0, "pull": 0.0}, "limit": {"spring": [wheel.MOST["spring"]] * many, "friction": wheel.MOST["friction"], "pull": wheel.MOST["pull"]}}[kind]
    bench.seed(0)
    shift = json.loads(VIDEO.with_suffix(".aim.json").read_text())["shift"]
    loaded = comma.load_for_graphics_card()
    real, car = comma.Model(loaded, shift), Car(comma.Openpilot(loaded, shift, np.arange(400, 700, 20.0)), shift, start, aim, learns)
    video, pace, speed = cv2.VideoCapture(str(VIDEO)), comma.Pace(), None
    video.set(cv2.CAP_PROP_POS_MSEC, BEGIN * 1000)
    while video.grab():
        t = video.get(cv2.CAP_PROP_POS_MSEC) / 1000
        if t > END:
            break
        if not pace.wants(t):
            continue
        frame = video.retrieve()[1]
        motion = real.step(frame)["motion"]
        now = max(0.1, float(motion[0]) / SPEED_SEEN)
        speed = now if speed is None else speed + 0.05 * (now - speed)
        car.drive(t, frame, speed, float(motion[5]) / TURN_SEEN / now, t > BEGIN + 4)
    log = np.array(car.log)
    print(f"{' '.join(sys.argv[1:])}, last speed {speed * 2.237:.0f} mph")
    for a in np.arange(log[0, 0], END - 5, 10):
        part = log[(log[:, 0] >= a) & (log[:, 0] < a + 10)]
        late = min(range(0, 30), key=lambda k: np.abs(part[:-30, 2] - part[k:len(part) - 30 + k, 3]).mean()) / comma.RATE
        print(f"  {a - log[0, 0]:3.0f} s: right of the middle {part[:, 1].mean():+.2f} m, sways by {part[:, 1].std():.2f}, wheel sways {part[:, 3].std():.2f} deg, off {np.abs(part[:, 2] - part[:, 3]).mean():.2f}, late {late:.2f}")
    print("  learned", car.wheel.learned.values(), f"bend {car.place.bend:+.3f}")
