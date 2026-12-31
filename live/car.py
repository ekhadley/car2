"""What the car's messages say. "What this car sends" in notes/power_steering_computer.md lists where each value is and how it was checked."""
import time

STRAIGHT = -2.4  # what the car's angle reads when it drives straight. Fitted to the drive of 2026-12-25, where parked by eye gave -2.9
MOST_AGE = {"025": 0.25, "0B4": 0.25, "260": 0.25, "224": 0.5, "394": 2.0, "3BC": 5.0}  # seconds until a message counts as missing. In that drive they came every 12, 24, 20, 24, 300 and 1000 ms
GEARS = {0x20: "P", 0x10: "R", 0x08: "N", 0x00: "D"}


def signed(data):
    return int.from_bytes(data[:2], "big", signed=True)


class Car:
    def __init__(self):
        self.data, self.seen = {}, {}

    def update(self, msg_id, data, now=None):
        self.data[msg_id] = data
        self.seen[msg_id] = time.monotonic() if now is None else now

    def missing(self, now):
        """IDs that have not come for too long."""
        return [i for i, most in MOST_AGE.items() if now - self.seen.get(i, -1e9) > most]

    @property
    def angle(self):
        """Steering wheel, degrees from straight ahead, positive is left."""
        d = self.data["025"]
        steps, tenths = signed(d) & 0xFFF, d[4] >> 4
        return (steps - 4096 if steps > 2047 else steps) * 1.5 + (tenths - 16 if tenths > 7 else tenths) * 0.1 - STRAIGHT

    @property
    def turning(self):
        """How fast the steering wheel turns, in degrees per second, positive is left."""
        d = self.data["025"]
        rate = (d[4] & 0xF) << 8 | d[5]
        return rate - 4096 if rate > 2047 else rate

    @property
    def speed(self):
        """Meters per second."""
        return int.from_bytes(self.data["0B4"][5:7], "big") * 0.01 / 3.6

    @property
    def seen_torque(self):
        """Nm that the power steering computer believes the driver pushes with, positive is left."""
        return signed(self.data["260"][1:3]) / 100

    @property
    def assist(self):
        return signed(self.data["260"][5:7])

    @property
    def gear(self):
        return GEARS[self.data["3BC"][1]]

    @property
    def brake(self):
        return bool(self.data["224"][0] & 0x20)

    @property
    def warning(self):
        """True when the power steering reports a fault."""
        return self.data["394"] != b"\0\0"

    @property
    def blinker(self):
        """"left", "right" or "". The message comes only when it changes and about every 10 seconds, so it may be missing at the start."""
        return {0x10: "left", 0x20: "right"}.get(self.data["614"][3], "") if "614" in self.data else ""

    @property
    def cruise(self):
        """Whether cruise control holds a speed now. Its main switch is another bit, 0x10."""
        return bool(self.data["399"][1] & 0x02) if "399" in self.data else False
