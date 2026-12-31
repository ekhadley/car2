"""How much to push the steering so that the wheel goes to an angle. Angles are degrees and pushes Nm, both positive to the left.

A push is only a torque that the car's computer believes in. What turns the wheel is the motor's help, and that grows with the push in a curve (motor_help). So this works out the help that it needs, and then finds the push that gives it.
The help is in thousands of the units that the car reports (Car.assist / 1000).

    help = KP * error + KD * (how fast the wanted angle moves - how fast the wheel turns) + KH * wanted angle + KF in the direction that the wanted angle moves + a slowly growing part

The error is taken LEAD seconds ahead, because the motor follows late. KH is what it takes to hold the wheel off center, and KF what it takes against friction to get it moving.
Measured on 2026-12-31: the curve, parked (it explains over 99% of the help), and how much of that help is left at each speed, from a drive of 17 minutes.
The gains and MAX_ACC come from a model of the rolling wheel, fitted to five tests at 10 to 16 mph with the controller in the loop (scratch/fit_loop.py). It has friction of 0.2 of help, 0.04 per degree toward the center, a motor lag of 35 ms, and the angle arrives up to 30 ms late.
On the parked car, whose tires grip, they are slow. At higher speeds nothing but the help is measured.
"""
import math

import numpy as np

SPEEDS = [0, 8.3, 13.9, 19.4, 25]           # m/s
HOLD = [0.10, 0.06, 0.107, 0.117, 0.267]    # Nm per degree that the driver's hands need, fitted to the drive of 2026-12-25. fake_car.py and simulate.py use them
HELP_SPEEDS = [0, 3.1, 6.3, 9, 13, 18, 22, 26]                  # m/s
HELP = [1.0, 0.58, 0.40, 0.35, 0.35, 0.33, 0.31, 0.29]       # the motor's help at that speed, compared with parked
NOTHING, BEND, SLOPE = 0.32, 0.42, 2.28     # the curve: no help below NOTHING Nm, and SLOPE per Nm once it is about BEND past that
PUSHES = np.linspace(0, 6, 601)

KP = 0.23           # help per degree
KD = 0.017          # help per degree per second
KI = 0.3            # help per degree and second
KH = 0.01           # help per wanted degree
KF = 0.22           # help
LEAD = 0.015        # seconds
CLOSE = 0.3         # degrees of error at which the slowly growing part stops growing. Friction holds the wheel there, and more would make it creep and jump
MAX_RATE = 40       # degrees per second that the wanted angle may move
MAX_ACC = 80        # degrees per second² by which that may change, so that the wheel can keep up and doesn't shoot past
MAX_SUM = 3.0       # help that the slowly growing part may reach


def motor_help(push, speed):
    past = np.maximum(np.abs(push) - NOTHING, 0)
    return np.sign(push) * np.interp(speed, HELP_SPEEDS, HELP) * SLOPE * (past - BEND * (1 - np.exp(-past / BEND)))


class Wheel:
    def __init__(self, max_push):
        self.max_push = max_push
        self.release(0.0)

    def release(self, angle):
        """Forget everything and start from the wheel's present angle."""
        self.target, self.pace, self.sum = angle, 0.0, 0.0   # pace: how fast the wanted angle moves, in degrees per second

    def push(self, wanted, angle, turning, speed, dt, share=1.0):
        """turning is in degrees per second. share is 1 when the program steers alone, and goes to 0 as the driver takes over."""
        if share == 0:
            self.release(angle)
            return 0.0
        gap = wanted - self.target
        fastest = math.copysign(min(MAX_RATE, math.sqrt(2 * MAX_ACC * abs(gap))), gap)   # so that it can still stop there
        self.pace += float(np.clip(fastest - self.pace, -MAX_ACC * dt, MAX_ACC * dt))
        if abs(gap) < 0.02 and abs(self.pace) < 1.5 * MAX_ACC * dt:
            self.pace = gap / dt
        self.target += self.pace * dt
        error = self.target - angle
        coming = error + LEAD * (self.pace - turning)
        help_ = KP * coming + KD * (self.pace - turning) + KH * self.target + KF * float(np.clip(self.pace / 5, -1, 1)) + self.sum
        push = float(np.sign(help_) * np.interp(abs(help_), motor_help(PUSHES, speed), PUSHES))
        if share == 1 and abs(error) > CLOSE and (abs(push) < self.max_push or push * error < 0):  # not while it can't push harder, or it would have to unwind later
            self.sum = float(np.clip(self.sum + KI * error * dt, -MAX_SUM, MAX_SUM))
        return share * float(np.clip(push, -self.max_push, self.max_push))
