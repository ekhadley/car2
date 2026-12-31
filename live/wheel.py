"""How much to push the steering so that the wheel goes to an angle. Angles are degrees and pushes Nm, both positive to the left.

The numbers come from how Ethan steered in the drive of 2026-12-25 (11 minutes, up to 98 km/h). His torque was explained to about 80% by
    torque = HOLD * angle + DAMPING * degrees per second + FRICTION in the direction of the movement
The gains were chosen in a calculation with that model, not on the road.
"""
import numpy as np

SPEEDS = [0, 8.3, 13.9, 19.4, 25]           # m/s
HOLD = [0.10, 0.06, 0.107, 0.117, 0.267]    # Nm per degree. The first is from the parked tests: 2 Nm turned the wheel 19 degrees
FRICTION = 0.4      # Nm. The fit says 0.55. Less than that doesn't make the wheel hunt back and forth
CLOSE = 1.0         # degrees of error at which all of FRICTION is added
P = 0.25            # Nm per degree
I = 0.4             # Nm per degree and second
BRAKE = 0.0         # Nm per degree per second that the wheel turns faster than the wanted angle moves
MAX_RATE = 20       # degrees per second that the wanted angle may move
MAX_SUM = 1.0       # Nm that the slowly growing part may reach


class Wheel:
    def __init__(self, max_push):
        self.max_push = max_push
        self.release(0.0)

    def release(self, angle):
        """Forget everything and start from the wheel's present angle."""
        self.target, self.sum = angle, 0.0

    def push(self, wanted, angle, turning, speed, dt, share=1.0):
        """share is 1 when the program steers alone, and goes to 0 as the driver takes over."""
        if share == 0:
            self.release(angle)
            return 0.0
        step = float(np.clip(wanted - self.target, -MAX_RATE * dt, MAX_RATE * dt))
        self.target += step
        error = self.target - angle
        push = float(np.interp(speed, SPEEDS, HOLD)) * self.target + FRICTION * float(np.clip(error / CLOSE, -1, 1)) + P * error + self.sum + BRAKE * (step / dt - turning)
        if share == 1 and (abs(push) < self.max_push or push * error < 0):  # not while it can't push harder, or it would have to unwind later
            self.sum = float(np.clip(self.sum + I * error * dt, -MAX_SUM, MAX_SUM))
        return share * float(np.clip(push, -self.max_push, self.max_push))
