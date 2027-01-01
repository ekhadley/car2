"""Decides when the program steers and how hard it pushes. It has no hardware in it: drive.py calls tick() 50 times a second and sends the result to the ESP.

What was asked for (mode):
    off     relays off, the sensor is connected straight to the steering computer
    pass    the driver's push goes through the ESP, nothing is added
    lane    follow the lane
    angle   hold the wheel at the angle from the settings, for tests
    push    add the push from the settings, for tests
What happens (state):
    off, switching, pass
    steering    it pushes
    driver      the driver is steering, and the program has given way
    waiting     it would steer, but something is in the way (why). It goes on by itself as soon as that is over
A fault ends the mode, and then it has to be switched on again.
"""
import math

from steer import most_angle
from wheel import Wheel

MAX_PUSH = 3.0           # Nm. The ESP has the same limit
LANE_SPEEDS = (8, 31)    # m/s, 29 to 112 km/h: where it follows the lane. Claude's guess. Below that, turns are too tight for it
GIVE_WAY = (1.0, 2.5)    # Nm from the driver's hands where its push begins to fade, and where it is gone. Claude's guess. Ethan usually steers with 0.7, and 2.5 was tried while parked
RETURN = 1.0             # seconds in which the push comes back after the driver lets go
FADE = 0.7               # seconds in which the push goes away when the lane is lost. At once would let the wheel spring back in a curve. Claude's guess
MAX_ANGLE = 45           # degrees at the wheel. Past that it stops, because nothing it does needs that much
ESP_SILENCE = 0.5        # seconds without an answer
SWITCH_TIME = 0.5        # seconds for the ESP to switch on
CALM = 1.0               # Nm from the hands: above that it doesn't switch the relays, since that was only tried hands off


class Pilot:
    def __init__(self, mode="off", learned=None):
        self.mode = mode
        self.state = mode
        self.why = ""
        self.asked = None           # when switching on was asked for, until the ESP has done it
        self.share = 0.0            # 1: the program steers, 0: the driver does
        self.push = 0.0
        self.last_angle = None      # the last one that followed the lane
        self.wheel = Wheel(MAX_PUSH, learned)
        self.settings = {"angle": 0.0, "push": 0.0, "hands": "fade", "brake": "keep"}   # hands: fade or stop. brake: keep or pause

    def request(self, mode, now):
        assert mode in ("off", "pass", "lane", "angle", "push"), mode
        if mode != "off" and self.mode == "off":
            self.asked = now
        self.mode, self.why, self.share = mode, "", 0.0

    def set(self, **settings):
        for key, value in settings.items():
            choices = {"hands": ("fade", "stop"), "brake": ("keep", "pause")}
            if key in choices:
                assert value in choices[key], value
            else:
                value = float(value)
                assert math.isfinite(value) and abs(value) <= {"angle": 15, "push": MAX_PUSH}[key], value
            self.settings[key] = value

    def end(self, mode, why):
        self.mode, self.why = mode, why

    def problem(self, now, car, esp, lane_angle):
        """What keeps it from steering right now, or ""."""
        if self.mode != "lane":
            return ""
        if car.gear != "D":
            return f"gear is {car.gear}"
        if car.speed < LANE_SPEEDS[0]:
            return "too slow"
        if car.speed > LANE_SPEEDS[1]:
            return "too fast"
        if car.blinker:
            return "blinker"
        if car.brake and self.settings["brake"] == "pause":
            return "brake"
        if lane_angle is None:
            return "no lane"
        return ""

    def tick(self, now, dt, car, esp, esp_seen, lane_angle):
        """lane_angle: the wheel angle that follows the lane, in degrees to the left, or None. Returns the command for the ESP and its push."""
        before, self.push = self.push, 0.0
        if self.mode == "off":
            self.state = "off"
            return "off", 0.0

        missing = car.missing(now)
        if now - esp_seen > ESP_SILENCE:
            self.end("off", "the ESP does not answer")
        elif esp.mode == "fault":
            self.end("off", f"the torque sensor's signals don't add up: {esp.red} and {esp.green} mV")
        elif "394" not in missing and car.warning:
            self.end("off", f"the car reports a steering fault: 0x394 is {car.data['394'].hex()}")
        elif self.asked is not None and esp.mode != "pass":
            if esp.mode == "off" and abs(esp.hands) > CALM:
                self.end("off", f"let go of the wheel to switch on, it feels {abs(esp.hands):.1f} Nm")
            elif now - self.asked > SWITCH_TIME:
                self.end("off", "the ESP did not switch on")
            else:
                self.state = "switching"
                return ("start" if esp.mode == "off" else "on"), 0.0
        elif self.asked is None and esp.mode == "off":
            self.end("off", "the ESP restarted by itself")
        if self.mode == "off":
            self.state, self.asked = "off", None
            return "off", 0.0
        self.asked = None

        if self.mode != "pass":
            if missing:
                self.end("pass", f"no {', '.join('0x' + i for i in missing)} from the car")
            elif abs(car.angle) > MAX_ANGLE:
                self.end("pass", f"the wheel is at {car.angle:.0f} degrees")
            elif self.settings["hands"] == "stop" and abs(esp.hands) >= GIVE_WAY[1]:
                self.end("pass", "the driver took over")
        if self.mode == "pass":
            self.state, self.share = "pass", 0.0
            self.wheel.release(0.0)
            return "on", 0.0

        problem = self.problem(now, car, esp, lane_angle)
        room = min(1.0, max(0.0, (GIVE_WAY[1] - abs(esp.hands)) / (GIVE_WAY[1] - GIVE_WAY[0])))
        if self.settings["hands"] == "stop":
            room = 1.0
        if problem == "no lane":
            room, lane_angle = min(room, max(0.0, self.share - dt / FADE)), self.last_angle
        elif problem:
            room = 0.0
        self.last_angle = lane_angle
        share, self.share = self.share, min(room, self.share + dt / RETURN)
        self.state = "waiting" if problem else "driver" if room < 0.5 else "steering"
        self.why = problem
        if self.mode == "push":
            self.push = self.share * self.settings["push"]
        else:
            wanted = lane_angle if self.mode == "lane" else self.settings["angle"]
            most = most_angle(car.speed)
            self.push = self.wheel.push(None if wanted is None else min(most, max(-most, wanted)), car.angle, car.turning, car.speed, dt, self.share)
            if problem == "no lane":   # the push that was there when it lost the lane only shrinks, whatever the wheel does
                low, high = sorted((0.0, esp.push))
                self.push = min(high, max(low, before)) * self.share / share if share else 0.0
        return "on", self.push
