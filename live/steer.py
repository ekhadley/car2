"""Steering wheel angle from the cleaned lane, by aiming at a point ahead (pure pursuit).

python live/steer.py data/DRIVE.res18-clean.json     adds the steering to that file, and the viewer draws it

It aims at the usual position in the lane LOOK_AHEAD seconds down the road, takes the arc from the car to that point, and converts the
arc into a steering wheel angle. Positive is right. Replaying a video cannot show whether the car would stay in the lane,
since the car in the video does not react. It only shows what the controller would ask for at each moment.
"""
import argparse
import json
from pathlib import Path

import numpy as np

from track import CENTER_X, FOCAL, HEIGHT, HORIZON, x_of

SPEED = 24.6           # m/s, 55 mph, assumed for the whole drive until the speed is read from the car
LOOK_AHEAD = 1.5       # seconds
SLOWEST = 5            # m/s. Below this it looks as far ahead as at this speed, since the road right in front of the car is outside the picture
WHEELBASE = 2.66       # meters
STEERING_RATIO = 18.5  # degrees at the steering wheel per degree at the front wheels. Fitted to wheel angle, speed and yaw rate in the drive of 2026-12-25
UNDERSTEER = 0.0014    # s^2/m, extra front wheel angle needed at speed. Same fit, but uncertain: only 32 s of it were above 80 km/h
USUAL_OFFSET = 0.30    # meters right of the lane center where the camera sat on the first drive. It aims to stay there, since it is
                       # not known how much of this is the camera sitting off the middle of the car and how much is driving habit
MAX_LATERAL = 1.5      # m/s^2 of sideways acceleration, which is 9 degrees at the wheel at 55 mph. Ethan's choice. In the recorded drives he needed more than this about 0.5% of the time, and more than 1.0 about 2%. The tires can do about 8 on a dry road
MAX_ANGLE = 15         # degrees at the steering wheel, at any speed
MAX_RATE = 20          # degrees per second
SMOOTH_TIME = 0.2      # seconds, evens out jitter
CENTER_TIME = 60       # seconds, how slowly the straight-ahead direction follows the average road direction


def wheel_angle(curvature, speed):
    """Steering wheel degrees that hold an arc of this curvature (1/meters)."""
    return np.degrees(curvature * (WHEELBASE + UNDERSTEER * speed ** 2)) * STEERING_RATIO


def look_ahead(speed):
    """Meters down the road to the point that it aims at."""
    return LOOK_AHEAD * max(speed, SLOWEST)


def most_angle(speed):
    """The largest steering wheel angle that it asks for, in degrees."""
    return min(MAX_ANGLE, wheel_angle(MAX_LATERAL / max(speed, 1) ** 2, speed))


class Controller:
    def __init__(self):
        self.center = CENTER_X   # image column straight ahead of the car; learned, so a slightly turned camera does not cause a pull
        self.offset = USUAL_OFFSET
        self.angle, self.t = 0.0, None

    def update(self, t, lane, speed):
        """lane is Tracker.lane, or None when off. Returns the wheel angle and the aim point in pixels, or None when off."""
        dt = 0 if self.t is None else min(t - self.t, 0.2)
        self.t = t
        if lane is None:
            self.angle = 0.0
            return None
        middle = (lane[0] + lane[1]) / 2
        self.center += (middle[0] - self.center) * dt / CENTER_TIME
        distance = look_ahead(speed)
        row = HORIZON + HEIGHT * FOCAL / distance
        x = float(x_of(middle, row)) + self.offset * FOCAL / distance
        sideways = (x - self.center) * distance / FOCAL
        wanted = np.clip(wheel_angle(2 * sideways / distance ** 2, speed), -most_angle(speed), most_angle(speed))
        change = (wanted - self.angle) * dt / (SMOOTH_TIME + dt)
        self.angle += float(np.clip(change, -MAX_RATE * dt, MAX_RATE * dt))
        return self.angle, (x, row)


PLACE_RATE = 0.02      # m/s^2 of sideways acceleration, for each second that the car is 1 m from its place. With openpilot's model that takes about 15 s to move over, a calculation
MOST_BEND = 0.2        # m/s^2, the most that this may add
HABIT_TIME = 90        # seconds of the driver's own steering on straight road in which most of the place is learned anew
STRAIGHT = 0.0005      # 1/m, less bend than that counts as straight road
MOST_PLACE = 0.6       # meters from the middle of the lane


class Place:
    """Where in the lane the car should be, for openpilot's model, which otherwise picks its own place. All in meters right of the middle of the lane, where the camera is.

    While the driver steers, it learns where they like to be. While the program steers, it slowly adds a little steering until the car is there.
    """

    def __init__(self, aim, bend=0.0):
        self.aim, self.bend, self.t = aim, bend, None

    def update(self, t, seen, speed, who):
        """seen is what comma.py found in the picture from the time t. who steers: "program", "driver" or ""."""
        dt = 0 if self.t is None else min(max(t - self.t, 0), 0.2)
        self.t = t
        if seen["state"] != "both" or speed < 13:
            return
        if who == "program":
            self.bend = float(np.clip(self.bend + PLACE_RATE * (self.aim - seen["offset"]) * dt, -MOST_BEND, MOST_BEND))
        elif who == "driver" and abs(seen["curvature"]) < STRAIGHT and abs(seen["offset"]) < MOST_PLACE:
            self.aim += (seen["offset"] - self.aim) * dt / HABIT_TIME

    def angle(self, speed):
        """Degrees at the steering wheel to add. Positive is right."""
        return float(wheel_angle(self.bend / max(speed, 8) ** 2, speed))


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("run", type=Path, help="a cleaned run from track.py")
    args = ap.parse_args()
    run = json.loads(args.run.read_text())
    controller = Controller()
    run |= {"steer": [], "aim": [], "ahead": []}
    run["steering"] = {"max": round(float(most_angle(SPEED)), 1), "horizon": HORIZON, "focal": FOCAL, "height": HEIGHT, "distance": LOOK_AHEAD * SPEED, "degrees_per_curvature": float(wheel_angle(1, SPEED))}
    for t, state, lane in zip(run["t"], run["state"], run["lane"]):
        result = controller.update(t, None if state == "off" else np.array(lane), SPEED)
        run["steer"].append(None if result is None else round(result[0], 2))
        run["aim"].append(None if result is None else [round(result[1][0], 1), round(result[1][1], 1)])
        run["ahead"].append(round(float(controller.center), 1))
    args.run.write_text(json.dumps(run, separators=(",", ":")))
    print(f"added steering to {args.run}")
