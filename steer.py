"""Steering wheel angle from the cleaned lane, by aiming at a point ahead (pure pursuit).

python steer.py data/DRIVE.res18-clean.json     adds the steering to that file, and the viewer draws it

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
WHEELBASE = 2.66       # meters
STEERING_RATIO = 18.5  # degrees at the steering wheel per degree at the front wheels. Fitted to wheel angle, speed and yaw rate in the drive of 2026-12-25
UNDERSTEER = 0.0014    # s^2/m, extra front wheel angle needed at speed. Same fit, but uncertain: only 32 s of it were above 80 km/h
USUAL_OFFSET = 0.30    # meters right of the lane center where the camera sat on the first drive. It aims to stay there, since it is
                       # not known how much of this is the camera sitting off the middle of the car and how much is driving habit
MAX_LATERAL = 1.0      # m/s^2 of sideways acceleration, which is 6 degrees at the wheel at 55 mph. Claude's guess, about a tenth of what the tires can do on a dry road
MAX_ANGLE = 15         # degrees at the steering wheel, at any speed
MAX_RATE = 20          # degrees per second
SMOOTH_TIME = 0.2      # seconds, evens out jitter
HOLD_TIME = 0.3        # seconds without a lane that it bridges with the last angle
CENTER_TIME = 60       # seconds, how slowly the straight-ahead direction follows the average road direction


def wheel_angle(curvature, speed):
    """Steering wheel degrees that hold an arc of this curvature (1/meters)."""
    return np.degrees(curvature * (WHEELBASE + UNDERSTEER * speed ** 2)) * STEERING_RATIO


def most_angle(speed):
    """The largest steering wheel angle that it asks for, in degrees."""
    return min(MAX_ANGLE, wheel_angle(MAX_LATERAL / max(speed, 1) ** 2, speed))


class Controller:
    def __init__(self):
        self.center = CENTER_X   # image column straight ahead of the car; learned, so a slightly turned camera does not cause a pull
        self.offset = USUAL_OFFSET
        self.angle, self.t = 0.0, None
        self.aim, self.seen = None, None   # the last aim point, and when there was a lane

    def update(self, t, lane, speed):
        """lane is Tracker.lane, or None when off. Returns the wheel angle and the aim point in pixels, or None when off."""
        dt = 0 if self.t is None else min(t - self.t, 0.2)
        self.t = t
        if lane is None:
            if self.seen is not None and t - self.seen < HOLD_TIME:
                return self.angle, self.aim
            self.angle, self.seen = 0.0, None
            return None
        self.seen = t
        middle = (lane[0] + lane[1]) / 2
        self.center += (middle[0] - self.center) * dt / CENTER_TIME
        distance = LOOK_AHEAD * speed
        row = HORIZON + HEIGHT * FOCAL / distance
        x = float(x_of(middle, row)) + self.offset * FOCAL / distance
        sideways = (x - self.center) * distance / FOCAL
        wanted = np.clip(wheel_angle(2 * sideways / distance ** 2, speed), -most_angle(speed), most_angle(speed))
        change = (wanted - self.angle) * dt / (SMOOTH_TIME + dt)
        self.angle += float(np.clip(change, -MAX_RATE * dt, MAX_RATE * dt))
        self.aim = (x, row)
        return self.angle, self.aim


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
