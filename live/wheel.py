"""How much to push the steering so that the wheel goes to an angle. Angles are degrees and pushes Nm, both positive to the left.

A push is only a torque that the car's computer believes in. What turns the wheel is the motor's help, and that grows with the push in a curve (motor_help). So this works out the help that it needs, and then finds the push that gives it.
The help is in thousands of the units that the car reports (Car.assist / 1000).

    help = KP * error + KD * (how fast the wanted angle moves - how fast the wheel turns) + a slowly growing part + what it learned: spring * wanted angle + kick + pull

The kick gets the wheel unstuck: friction in the direction of the error, all of it from KICK_AT degrees on.

The error is taken LEAD seconds ahead, because the motor follows late.
It learns spring, friction and pull while it steers (Learned), from the moments when the wheel breaks free: the help at that moment was just enough. spring is what it takes to hold the wheel off center, and friction what it takes to get it moving, both at each speed. pull is what it takes to go straight.
drive.py keeps them in data/learned.json from one drive to the next.
Measured on 2026-12-31: the curve, parked (it explains over 99% of the help), and how much of that help is left at each speed, from a drive of 17 minutes.
MAX_ACC comes from a model of the rolling wheel, fitted to five tests at 10 to 16 mph with the controller in the loop (scratch/fit_loop.py). It has friction of 0.2 of help, 0.04 per degree toward the center, a motor lag of 35 ms, and the angle arrives up to 30 ms late.
KP and KD were chosen on the model of tools/bench.py with the angles that the lane asked for at 28 to 57 mph on 2026-12-31: calm at 30 mph, and still quick at 55.
On the parked car, whose tires grip, they are slow.
"""
import collections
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
START = {"spring": [0.02, 0.02, 0.03, 0.07, 0.13, 0.16], "friction": 0.2, "pull": 0.1}   # what it begins with, from the lane following at 55 mph and the tests at 10 to 17 mph of 2026-12-31. Between and above those it is a guess
MOST = {"spring": 0.25, "friction": 0.4, "pull": 1.0}   # it never learns more than this. With all of them at the limit and no learning, a light wheel shakes on the model of tools/learning.py: by up to 2.7 degrees at 22 mph, and 0.6 at 56
LEARN = 0.1             # how much of what was wrong about a breakaway it corrects. On the highway there are about 25 a minute
STILL = 20              # decisions, 0.4 s, for which the wheel has to stand still before a breakaway
BREAK = 12              # decisions, 0.24 s, in which it then has to move by MOVED
MOVED = 0.3             # degrees
MOTOR_LAG = 0.035       # seconds by which the motor's help follows the push, as in tools/bench.py
KICK_AT = 0.5           # degrees of error at which the kick is at full strength
SHAKING = 0.4           # degrees that the wheel shakes, in movements quicker than QUICK. Above that, friction at this speed shrinks. In the drives of 2026-12-31 it was 0.62 where the wheel shook at 30 mph, and 0.08 to 0.28 in the calm ones (medians)
QUICK = 0.15            # seconds
FORGET = 3              # seconds in which most of friction is gone while it shakes


def motor_help(push, speed):
    past = np.maximum(np.abs(push) - NOTHING, 0)
    return np.sign(push) * np.interp(speed, HELP_SPEEDS, HELP) * SLOPE * (past - BEND * (1 - np.exp(-past / BEND)))


def nearness(speed):
    """How much this speed says about each one in LEARN_SPEEDS."""
    return np.array([np.interp(speed, LEARN_SPEEDS, one) for one in np.eye(len(LEARN_SPEEDS))])


class Learned:
    """What it takes to move this wheel, in help. Learned from the moments when it breaks free."""

    def __init__(self, spring, friction, pull):
        self.spring, self.friction, self.pull = np.array(spring, float), friction * np.ones(len(LEARN_SPEEDS)), pull   # friction may be one number for all speeds

    def needed(self, target, error, speed):
        spring, friction = (float(np.interp(speed, LEARN_SPEEDS, values)) for values in (self.spring, self.friction))
        return spring * target + friction * float(np.clip(error / KICK_AT, -1, 1)) + self.pull

    def broke_free(self, help_, angle, way, speed):
        """The wheel stood still at this angle, and this help got it moving. way: 1 to the left, -1 to the right."""
        near = nearness(speed)
        wrong = help_ - (near @ self.spring * angle + near @ self.friction * way + self.pull)
        step = LEARN * wrong / ((angle ** 2 + 1) * (near @ near) + 1)   # so that large angles don't teach more than small ones
        self.spring = np.clip(self.spring + step * angle * near, 0, MOST["spring"])
        self.friction = np.clip(self.friction + step * way * near, 0, MOST["friction"])
        self.pull = float(np.clip(self.pull + step, -MOST["pull"], MOST["pull"]))

    def shakes(self, speed, dt):
        self.friction = self.friction * (1 - nearness(speed) * dt / FORGET)

    def at_limit(self, speed):
        """The names of what is as large as it may get, at this speed."""
        i = int(nearness(speed).argmax())
        return [name for name, value in (("spring", self.spring[i]), ("friction", self.friction[i]), ("pull", abs(self.pull))) if value > 0.99 * MOST[name]]

    def values(self):
        return {"spring": [round(float(v), 4) for v in self.spring], "friction": [round(float(v), 4) for v in self.friction], "pull": round(self.pull, 4)}


class Wheel:
    def __init__(self, max_push, learned=None):
        self.max_push = max_push
        self.learned = Learned(**(learned or START))
        self.release(0.0)

    def release(self, angle):
        """Forget everything and start from the wheel's present angle."""
        self.slow_angle, self.shaking, self.help = angle, 0.0, 0.0
        self.last = collections.deque(maxlen=STILL + BREAK)   # the angle and the motor's help, for the last decisions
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
        self.slow_angle += (angle - self.slow_angle) * dt / QUICK
        self.shaking = math.sqrt(self.shaking ** 2 + ((angle - self.slow_angle) ** 2 - self.shaking ** 2) * dt / 2)   # its size over the last 2 seconds
        coming = error + LEAD * (self.pace - turning)
        help_ = KP * coming + KD * (self.pace - turning) + self.learned.needed(self.target, error, speed) + self.sum
        push = float(np.sign(help_) * np.interp(abs(help_), motor_help(PUSHES, speed), PUSHES))
        if share == 1 and (abs(push) < self.max_push or push * error < 0):   # not while it can't push harder, or it would have to unwind later
            if abs(error) > CLOSE:
                self.sum = float(np.clip(self.sum + KI * error * dt, -MAX_SUM, MAX_SUM))
        sent = share * float(np.clip(push, -self.max_push, self.max_push))
        if share == 1 and speed >= LEARN_SPEEDS[0]:   # standing still, the tires hold the wheel, which says nothing about driving
            self.learn(angle, speed, dt)
        else:
            self.last.clear()
        self.help += (float(motor_help(sent, speed)) - self.help) * dt / (MOTOR_LAG + dt)
        return sent

    def learn(self, angle, speed, dt):
        if self.shaking > SHAKING:
            self.learned.shakes(speed, dt)
        self.last.append((angle, self.help))
        if len(self.last) < STILL + BREAK:
            return
        angles = np.array([a for a, _ in self.last])
        rest = angles[STILL - 1]
        if np.ptp(angles[:STILL]) < 0.15 and abs(angle - rest) > MOVED - 0.05:   # the car reports steps of 0.1 degrees
            last_still = np.flatnonzero(np.abs(angles - rest) < 0.15)[-1]
            self.learned.broke_free(self.last[last_still][1], rest, math.copysign(1, angle - rest), speed)
            self.last.clear()
