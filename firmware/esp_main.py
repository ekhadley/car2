"""Runs on the ESP32 (MicroPython) as main.py. It stands between the torque sensor and the power steering computer. Two relays choose what the computer hears: at rest the sensor itself, and switched on the two voltages that this creates on D26 (black wire) and D25 (white wire). D35 and D34 read the sensor's own two signals (red and green) through 3.3k and 6.8k resistors that scale them down. D23 switches both relays.

Commands over USB serial at 115200, one per line:
- "p 5": switch the relays on, pass the driver's push through, and add 5 steps of push (-20 to 20, positive is left). About 10 steps are 1 Nm.
- "off": switch the relays off. The sensor is connected to the computer.
- "?": change nothing.
- "crash": stop the program with an error, and "hang": stop it in an endless loop, for testing the watchdog.
A command that got garbled on the way changes nothing and is answered with "bad" and what came. Every other command is answered with one line: mode, the two levels, the sensor's two signals in mV at the pins, the slowest loop since the last answer in microseconds.

It switches on only while the sensor's two signals add up, and it copies their levels before that, so that the computer sees no jump. Modes: "off", "on" (the relays are switching, without added push), "pass" and "fault".
It switches the relays off again when the sensor's signals stop adding up. That is "fault", and it stays off until it gets "off". When no command comes for 200 ms it only drops the added push.
A hardware watchdog restarts the chip when a loop takes longer than 50 ms or the program stops. That releases the relays. Ctrl+C also releases them, and stops the watchdog, so that a new program can be installed.

MicroPython's DAC class sets the output pins up, without which nothing comes out. After that this writes the output registers directly, which is faster.
At every start it drives both pins high and low for a few ms and checks with their digital inputs that the voltage is really there. The relays are off then.
"""
import gc
import select
import sys
import time

from machine import ADC, DAC, Pin, mem32

relays = Pin(23, Pin.OUT, value=0)

REGISTERS = (0x3FF48488, 0x3FF48484)  # D26 for black, D25 for white
LEVEL_SHIFT = 19  # the level is bits 19-26
ON = 1 << 18  # output powered. When it is 0, the pin is let go
MANUAL = 1 << 10  # the ON bit decides, not the chip's sleep logic
RTC = 0x3FF48000
WATCHDOG = 50  # ms
TIMEOUT = 200  # ms
MIDDLE = (204, 206)  # 2.516 V each, as the car's computer sees them
MV_PER_STEP = 12.3  # at the outputs
SCALE = 6.8 / 10.1  # what the resistors leave of the sensor's voltage
OFFSET = -1.0  # steps, so that the computer sees the same push from the ESP as from the sensor. With the relays off it saw 0.597 Nm per 100 mV of red minus green, plus 0.11 Nm. At MIDDLE it sees 0.21 Nm
MAX_PUSH = 20
MAX_SHIFT = 49  # 255 - 206
SUM_LOW, SUM_HIGH = 4600 * SCALE, 5600 * SCALE  # mV at the pins. The car's computer allows 4850 to 5350
BAD_LOOPS = 10  # in a row, before switching off
SETTLE = 30  # ms, for the relays to stop bouncing
COLLECT = 20
COMMANDS = {b"off", b"?", b"crash", b"hang"} | {f"p {push}".encode() for push in range(-MAX_PUSH, MAX_PUSH + 1)}

red = ADC(Pin(35), atten=ADC.ATTN_11DB)
green = ADC(Pin(34), atten=ADC.ATTN_11DB)


def drive(a, b):
    mem32[REGISTERS[0]] = a << LEVEL_SHIFT | ON | MANUAL
    mem32[REGISTERS[1]] = b << LEVEL_SHIFT | ON | MANUAL


def feed():
    mem32[RTC + 0xA4] = 0x50D83AA1  # unlocks the watchdog's registers
    mem32[RTC + 0xA0] = 1 << 31
    mem32[RTC + 0xA4] = 0


def start_watchdog():
    mem32[RTC + 0xA4] = 0x50D83AA1
    mem32[RTC + 0x8C] = 0
    mem32[RTC + 0x90] = 150 * WATCHDOG  # its clock runs at about 150 kHz
    mem32[RTC + 0xA0] = 1 << 31
    mem32[RTC + 0x8C] = 1 << 31 | 4 << 28 | 7 << 14 | 7 << 11  # on, and it resets the whole chip
    mem32[RTC + 0xA4] = 0


def sensor():
    """Both signals in mV at the pins, each the average of 4 readings taken in turns."""
    r = g = 0
    for _ in range(4):
        r += red.read_uv()
        g += green.read_uv()
    return r // 4000, g // 4000


for pin, mux in ((25, 0x3FF49024), (26, 0x3FF49028)):
    DAC(Pin(pin))
    mem32[mux] |= 1 << 9  # digital input on, for the check
for level, high in ((230, 1), (20, 0)):
    drive(level, level)
    time.sleep_ms(5)
    pins = [mem32[0x3FF4403C] >> pin & 1 for pin in (25, 26)]
    assert pins == [high, high], f"D25 and D26 at level {level} read {pins}"
drive(*MIDDLE)
print("ready")

poll = select.poll()
poll.register(sys.stdin, select.POLLIN)
mode = "off"
levels = MIDDLE
push = 0
bad = 0
slowest = 0
text = b""
last = switched = time.ticks_ms()
before = time.ticks_us()
gain = 0.5 / SCALE / MV_PER_STEP  # half of the difference goes up on one wire, half down on the other
gc.disable()  # it would run rarely and take long. Collecting every COLLECT loops keeps each pause to about 1 ms
loops = 0
start_watchdog()
try:
    while True:
        feed()
        loops += 1
        if loops % COLLECT == 0:
            gc.collect()
        r, g = sensor()
        bad = 0 if SUM_LOW < r + g < SUM_HIGH else bad + 1
        if mode in ("on", "pass") and bad >= BAD_LOOPS:
            relays.value(0)
            mode = "fault"
            print("fault sensor", r, g)
        if mode == "on" and time.ticks_diff(time.ticks_ms(), switched) >= SETTLE:
            mode = "pass"
        shift = round((r - g) * gain + OFFSET) + (push if mode == "pass" else 0)
        shift = max(-MAX_SHIFT, min(MAX_SHIFT, shift))
        levels = (MIDDLE[0] + shift, MIDDLE[1] - shift)
        drive(*levels)
        now = time.ticks_us()
        slowest = max(slowest, time.ticks_diff(now, before))
        before = now
        if time.ticks_diff(time.ticks_ms(), last) >= TIMEOUT:
            push = 0
        if not poll.poll(0):
            continue
        letter = sys.stdin.buffer.read(1)  # one per loop, so that a command never holds up the driver's push
        if letter != b"\n":
            text += letter
            continue
        command, text = text, b""
        if command not in COMMANDS:
            print("bad", command)
            continue
        words = command.decode().split()
        if words[0] == "off":
            relays.value(0)
            mode = "off"
            push = 0
        elif words[0] == "p":
            push = int(words[1])
            if mode == "off" and bad == 0:
                relays.value(1)
                mode = "on"
                switched = time.ticks_ms()
        elif words[0] == "crash":
            raise RuntimeError("asked to")
        elif words[0] == "hang":
            while True:
                pass
        last = time.ticks_ms()
        print(mode, levels[0], levels[1], r, g, slowest)
        slowest = 0
except KeyboardInterrupt:
    relays.value(0)
    mem32[RTC + 0xA4] = 0x50D83AA1
    mem32[RTC + 0x8C] = 0  # watchdog off
    mem32[RTC + 0xA4] = 0
finally:
    relays.value(0)
