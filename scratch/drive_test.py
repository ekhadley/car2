"""Record the car's messages while driving and, when told to, send possible steering requests. Runs on Gale until stopped, in ~/lanecam: tmux new -d -s drive-test "python -u scratch/drive_test.py > drive_test.out 2>&1". A systemd user unit there has no permission for the adapter.

It starts listen-only. SENDING TO THE MOVING CAR starts when the file ~/lanecam/GO appears and stops at once when that file is deleted. Only for an empty lot, with a driver holding the wheel.

One round goes through STAGES, each with 16 s of sending: a steering amount that goes slowly to one side, stays there, goes to the other side and returns.
Sending pauses, and continues where it was, while the car is slower than 3 km/h or faster than 40 km/h, for 1 s after the driver pushes hard on the wheel, for 1 s after the ABS or stability control works, and while the car's messages are missing. Pressing the brake does not pause it.
A round ends when all stages are done, at a steering warning (0x394), or at a reaction: a new power steering status (0x262), or the motor pushing against the driver for 0.2 s, which never happened in the drive of 2026-12-25.
If the adapter is unplugged, it retries every 2 s and continues.

Gale speaks every change (voice/*.wav) and ticks every 2 s while it is sending.
Writes ~/lanecam/can_DATE_drivetest.log in the format of canlog.py, with sent messages as TX and the ID.
"""
import subprocess
import termios
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent.parent / "live"))
import probe_request as car
from can_adapter import Adapter

FOLDER = Path.home() / "lanecam"
GO = FOLDER / "GO"
STAGES = [  # kind, peak amount, copies per real message. The car's own amounts stay within 420
    ("speed", 800, 4),
    ("speed", 1600, 4),
]
STAGE_SECONDS = 16
WAVE = [(0, 0), (1, 1), (2.5, 1), (4.5, -1), (6, -1), (7, 0), (8, 0)]  # seconds, share of the peak
MAX_CHANGE = 1500  # amount per second, the limit that newer RAV4s accept
SLOWEST, FASTEST = 3, 40  # km/h
DRIVER_LIMIT = 500  # the torque sensor reads up to 700


def say(*names):
    """Speak one prompt after the other, without waiting for it."""
    print(time.strftime("%H:%M:%S"), *names, flush=True)
    subprocess.Popen(" && ".join(f"pw-play voice/{name}.wav" for name in names), shell=True)


def wave(t):
    t %= WAVE[-1][0]
    for (t0, a0), (t1, a1) in zip(WAVE, WAVE[1:]):
        if t <= t1:
            return a0 + (a1 - a0) * (t - t0) / (t1 - t0)


class Test:
    """The state of a round. It survives adapter problems."""

    def __init__(self):
        self.active = False
        self.sending = False
        self.said = None  # the last of "sending" and "paused" that was spoken
        self.changed_at = 0  # when `sending` last changed
        self.hold_until = 0
        self.opposing = 0

    def start(self):
        self.__init__()
        self.active = True
        self.stage, self.clock, self.amount, self.counter = 0, 0, 0, 0
        self.last = self.next_lka = self.next_camera = self.next_tick = time.time()
        self.due = []
        self.status = car.latest["262"][1]
        say("ready")

    def finish(self, reason):
        self.active = False
        GO.unlink(missing_ok=True)
        say(reason)

    def watch(self, messages):
        """Look at the car's messages for reasons to pause or to end the round."""
        now = time.time()
        for msg_id, data in messages:
            if msg_id == "0B4" and data[2:4] != b"\0\0" or msg_id == "223" and any(data[:7]):
                self.hold_until = now + 1
            elif msg_id == "260":
                driver, motor = (car.signed(int.from_bytes(data[i:i + 2], "big"), 16) for i in (1, 5))
                if abs(driver) > DRIVER_LIMIT:
                    self.hold_until = now + 1
                self.opposing = self.opposing + 1 if self.sending and abs(motor) > 1000 and driver * motor <= 0 else 0
                if self.opposing >= 10:
                    print(f"the motor pushes with {motor} against the driver's {driver}, stage {STAGES[self.stage]}, amount {self.amount}")
                    return self.finish("reaction")
            elif msg_id == "262" and data != self.status:
                print(f"0x262 is {data.hex()}, stage {STAGES[self.stage]}, amount {self.amount}")
                return self.finish("reaction")
            elif msg_id == "394" and data != b"\0\0":
                print(f"0x394 is {data.hex()}, stage {STAGES[self.stage]}, amount {self.amount}")
                return self.finish("warning")

    def allowed(self):
        now = time.time()
        fresh = all(msg_id in car.latest and now - car.latest[msg_id][0] < 0.5 for msg_id in ("0B4", "260", "262"))
        return fresh and SLOWEST <= speed() <= FASTEST and now > self.hold_until

    def step(self, messages):
        self.watch(messages)
        if not self.active:
            return
        now = time.time()
        elapsed, self.last = min(now - self.last, 0.05), now
        sending = self.allowed()
        if sending != self.sending:
            self.sending, self.changed_at = sending, now
            self.amount, self.due = 0, []
            self.next_lka = self.next_camera = now
        name = "sending" if sending else "paused"
        if name != self.said and now - self.changed_at > (0 if sending else 1.5):
            self.said = name
            say(*([name, f"test{self.stage + 1}"] if sending else [name]))
            self.next_tick = now + 2
        if not sending:
            return
        if now >= self.next_tick:
            self.next_tick = now + 2
            subprocess.Popen(["pw-play", "voice/tick.wav"])
        kind, peak, copies = STAGES[self.stage]
        self.clock += elapsed
        change = wave(self.clock) * peak - self.amount
        self.amount += max(-MAX_CHANGE * elapsed, min(MAX_CHANGE * elapsed, change))
        self.send(kind, copies, messages, now)
        if self.clock >= STAGE_SECONDS:
            self.stage, self.clock, self.amount, self.due = self.stage + 1, 0, 0, []
            if self.stage == len(STAGES):
                self.finish("done")
            else:
                say(f"test{self.stage + 1}")

    def send(self, kind, copies, messages, now):
        amount = round(self.amount).to_bytes(2, "big", signed=True)
        if kind == "speed":
            for msg_id, data in messages:
                if msg_id == "0B4":
                    self.due = [(now + i * car.COPY_GAP, data) for i in range(copies)]
            while self.due and self.due[0][0] <= now:
                data = self.due.pop(0)[1]
                car.send("0B4", car.with_checksum(0x0B4, data[:2] + amount + data[4:7]))
        else:
            if now >= self.next_lka:
                self.next_lka = now + 0.01
                car.send("2E4", car.with_checksum(0x2E4, bytes([0x80 | (self.counter % 64) << 1 | 1, *amount, 0])))
                self.counter += 1
            if now >= self.next_camera:
                self.next_camera = now + 0.025
                car.send("48B", bytes.fromhex("6606080A02000000"))


def speed():
    return int.from_bytes(car.latest["0B4"][1][5:7], "big") / 100


def session(test):
    """Read and send until the adapter has a problem."""
    adapter = car.adapter = Adapter()
    listen_only = not test.active
    adapter.open(listen_only)
    say("ready" if test.active else "listening")
    next_print = 0
    while True:
        messages = car.receive(0.001 if test.active else 0.05)
        now = time.time()
        if test.active and not GO.exists():
            test.finish("stopped")
        elif test.active:
            test.step(messages)
        elif GO.exists() and "262" in car.latest and now - car.latest["262"][0] < 0.5:
            adapter.close()
            listen_only = False
            adapter.open(listen_only)
            test.start()
        if not test.active and not listen_only:
            adapter.close()
            print("adapter errors:", adapter.ask(b"E"), flush=True)
            listen_only = True
            adapter.open(listen_only)
        if now >= next_print:
            next_print = now + 5
            car.log.flush()
            alive = "0B4" in car.latest and now - car.latest["0B4"][0] < 0.5
            state = f"stage {test.stage + 1} at {test.clock:.0f} s, {'sending' if test.sending else 'paused'}" if test.active else "listening"
            print(f"{time.strftime('%H:%M:%S')} {state}, {f'{speed():.0f} km/h' if alive else 'no messages from the car'}", flush=True)


if __name__ == "__main__":
    GO.unlink(missing_ok=True)
    test = Test()
    with open(FOLDER / f"can_{time.strftime('%Y-%m-%d_%H-%M-%S')}_drivetest.log", "w") as car.log:
        while True:
            try:
                session(test)
            except (AssertionError, OSError, termios.error) as problem:
                print(f"{type(problem).__name__}: {problem}")
                say("problem")
                time.sleep(2)
