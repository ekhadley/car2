"""How much to push the steering so that the wheel goes to an angle. Angles are degrees and pushes Nm, both positive to the left.

A push is only a torque that the car's computer believes in. What turns the wheel is the motor's help, and that grows with the push in a curve (motor_help). So this works out the help that it needs, and then finds the push that gives it.
The help is in thousands of the units that the car reports (Car.assist / 1000).

    help = KP * error + KD * (how fast the wanted angle moves - how fast the wheel turns) + a slowly growing part + what it learned: spring * wanted angle + friction in the direction that the wanted angle moves + pull

The error is taken LEAD seconds ahead, because the motor follows late.
It learns the last three while it steers (Learned), from which way the wheel is off: spring is what it takes to hold the wheel off center, which grows with the speed, friction what it takes to get it moving, and pull what it takes to go straight.
drive.py keeps them in data/learned.json from one drive to the next.
Measured on 2026-12-31: the curve, parked (it explains over 99% of the help), and how much of that help is left at each speed, from a drive of 17 minutes.
MAX_ACC comes from a model of the rolling wheel, fitted to five tests at 10 to 16 mph with the controller in the loop (scratch/fit_loop.py). It has friction of 0.2 of help, 0.04 per degree toward the center, a motor lag of 35 ms, and the angle arrives up to 30 ms late.
KP, KD and SLOW were chosen on the model of tools/bench.py with the angles that the lane asked for at 28 to 57 mph on 2026-12-31: calm at 30 mph, and still quick at 55.
On the parked car, whose tires grip, they are slow.
"""
import math

import numpy as np

SPEEDS = [0, 8.3, 13.9, 19.4, 25]           # m/s
HOLD = [0.10, 0.06, 0.107, 0.117, 0.267]    # Nm per degree that the driver's hands need, fitted to the drive of 2026-12-25. fake_car.py and simulate.py use them
HELP_SPEEDS = [0, 3.1, 6.3, 9, 13, 18, 22, 26]                  # m/s
HELP = [1.0, 0.58, 0.40, 0.35, 0.35, 0.33, 0.31, 0.29]       # the motor's help at that speed, compared with parked
NOTHING, BEND, SLOPE = 0.32, 0.42, 2.28     # the curve: no help below NOTHING Nm, and SLOPE per Nm once it is about BEND past that
PUSHES = np.linspace(0, 6, 601)

KP = 0.15           # help per degree
KD = 0.025          # help per degree per second
KI = 0.3            # help per degree and second
LEAD = 0.015        # seconds
CLOSE = 0.3         # degrees of error at which the slowly growing part stops growing. Friction holds the wheel there, and more would make it creep and jump
MAX_RATE = 40       # degrees per second that the wanted angle may move
MAX_ACC = 80        # degrees per second² by which that may change, so that the wheel can keep up and doesn't shoot past
MAX_SUM = 3.0       # help that the slowly growing part may reach

LEARN_SPEEDS = [5, 10, 15, 20, 25, 30]      # m/s
START = {"spring": [0.02, 0.02, 0.03, 0.07, 0.13, 0.16], "friction": 0.1, "pull": 0.1}   # what it begins with, from the lane following at 55 mph and the tests at 10 to 17 mph of 2026-12-31. Between and above those it is a guess
MOST = {"spring": 0.25, "friction": 0.25, "pull": 1.0}   # it never learns more than this. tools/learning.py checks that the wheel stays steady with all of them at the limit
LEARN_SPRING = 0.01     # help per degree, for each second that the wheel is 1 degree behind at a wanted angle of 1 degree
LEARN_FRICTION = 0.02   # help, for each second that the wheel is 1 degree behind a wanted angle that moves
PULL_TIME = 20          # seconds in which the slowly growing part moves over to pull
SLOW = 0.8              # seconds over which the wanted angle's pace is evened out for friction, its push and its learning. Without that it answered every quick back and forth, and the wheel shook by 2 degrees at 30 mph on 2026-12-31
SHAKING = 0.6           # degrees that the error shakes, quicker than it follows any curve. Above that, friction shrinks instead. It was up to 1.8 in the shaking at 30 mph, and 0.4 on the same road when it was calm
FORGET = 3              # seconds in which most of friction is gone while it shakes
PACE = 2.0              # degrees per second of the wanted angle at which it pushes with all of friction. Less at a slower pace, so that it doesn't flip with every small change


def motor_help(push, speed):
    past = np.maximum(np.abs(push) - NOTHING, 0)
    return np.sign(push) * np.interp(speed, HELP_SPEEDS, HELP) * SLOPE * (past - BEND * (1 - np.exp(-past / BEND)))


class Learned:
    """What it takes to move this wheel, in help. Learned from the error: when the wheel stays behind a wanted angle, the part that should have brought it there was too small."""

    def __init__(self, spring, friction, pull):
        self.spring, self.friction, self.pull = np.array(spring, float), friction, pull

    def needed(self, target, pace, speed):
        return float(np.interp(speed, LEARN_SPEEDS, self.spring)) * target + self.friction * float(np.clip(pace / PACE, -1, 1)) + self.pull

    def update(self, target, pace, error, shaking, speed, dt):
        near = np.array([np.interp(speed, LEARN_SPEEDS, one) for one in np.eye(len(LEARN_SPEEDS))])   # how much this speed says about each one in the list
        self.spring = np.clip(self.spring + LEARN_SPRING * error * target * near * dt, 0, MOST["spring"])
        if shaking > SHAKING:
            self.friction *= 1 - dt / FORGET
            return
        self.friction = float(np.clip(self.friction + LEARN_FRICTION * error * np.clip(pace / PACE, -1, 1) * dt, 0, MOST["friction"]))

    def take_over(self, part):
        """Move this much of the slowly growing part to pull. Returns what fit."""
        before = self.pull
        self.pull = float(np.clip(before + part, -MOST["pull"], MOST["pull"]))
        return self.pull - before

    def values(self):
        return {"spring": [round(float(v), 4) for v in self.spring], "friction": round(self.friction, 4), "pull": round(self.pull, 4)}


class Wheel:
    def __init__(self, max_push, learned=None):
        self.max_push = max_push
        self.learned = Learned(**(learned or START))
        self.release(0.0)

    def release(self, angle):
        """Forget everything and start from the wheel's present angle."""
        self.slow_error = self.shaking = 0.0
        self.target, self.pace, self.slow_pace, self.sum = angle, 0.0, 0.0, 0.0   # pace: how fast the wanted angle moves, in degrees per second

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
        self.slow_pace += (self.pace - self.slow_pace) * dt / SLOW
        error = self.target - angle
        self.slow_error += (error - self.slow_error) * dt / 0.4
        self.shaking = math.sqrt(self.shaking ** 2 + ((error - self.slow_error) ** 2 - self.shaking ** 2) * dt / 2)   # its size over the last 2 seconds
        coming = error + LEAD * (self.pace - turning)
        help_ = KP * coming + KD * (self.pace - turning) + self.learned.needed(self.target, self.slow_pace, speed) + self.sum
        push = float(np.sign(help_) * np.interp(abs(help_), motor_help(PUSHES, speed), PUSHES))
        if share == 1 and (abs(push) < self.max_push or push * error < 0):   # not while it can't push harder, or it would have to unwind later
            if abs(error) > CLOSE:
                self.sum = float(np.clip(self.sum + KI * error * dt, -MAX_SUM, MAX_SUM))
            if speed >= LEARN_SPEEDS[0]:   # standing still, the tires hold the wheel, which says nothing about driving
                self.learned.update(self.target, self.slow_pace, error, self.shaking, speed, dt)
                self.sum -= self.learned.take_over(self.sum * dt / PULL_TIME)
        return share * float(np.clip(push, -self.max_push, self.max_push))
