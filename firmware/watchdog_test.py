# Holds the relay on with a 50 ms hardware watchdog, then breaks the program on purpose. The host times the last sign of life against the chip's reset message.
import re, serial, time
DEVICE = """
from machine import Pin, mem32, disable_irq
from time import ticks_ms, ticks_diff, sleep_ms
RTC = 0x3FF48000
def feed():
    mem32[RTC + 0xA4] = 0x50D83AA1
    mem32[RTC + 0xA0] = 1 << 31
    mem32[RTC + 0xA4] = 0
def start(ms):
    mem32[RTC + 0xA4] = 0x50D83AA1
    mem32[RTC + 0x8C] = 0
    mem32[RTC + 0x90] = 150 * ms
    mem32[RTC + 0xA0] = 1 << 31
    mem32[RTC + 0x8C] = 1 << 31 | 4 << 28 | 7 << 14 | 7 << 11
    mem32[RTC + 0xA4] = 0
pin = Pin(23, Pin.OUT, value=0)
start(50)
pin.value(1)
begin = ticks_ms()
while ticks_diff(ticks_ms(), begin) < LENGTH:
    feed()
    print("alive")
    sleep_ms(5)
CRASH
"""
CASES = [("program error", 1500, "raise MemoryError"), ("stuck in a loop", 1500, "while True: pass"), ("stuck with interrupts off", 1500, "disable_irq()\nwhile True: pass"), ("no crash for 6 s, then error", 6000, "raise MemoryError")]
port = serial.Serial(None, 115200, timeout=0.002)
port.port, port.dtr, port.rts = "/dev/ttyUSB0", False, False
port.open()
for name, length, crash in CASES * 2:
    port.write(b"\r\x03\x03"); time.sleep(0.3); port.write(b"\r\x01"); time.sleep(0.3); port.reset_input_buffer()
    port.write(DEVICE.replace("LENGTH", str(length)).replace("CRASH", crash).encode() + b"\x04")
    seen, alive, first, reset, begin = b"", None, None, None, time.time()
    while time.time() - begin < length / 1000 + 2.5:
        got = port.read(64)
        if not got: continue
        now = time.time()
        seen += got
        if b"alive" in got or seen.count(b"alive") and reset is None and b"rst:" not in seen and seen.endswith(b"alive\r\n"):
            alive = now
            first = first or now
        if reset is None and b"rst:" in seen: reset = now
    kind = re.search(rb"rst:[^\r\n]*?\)", seen)
    print(f"{name}: ran {alive - first if alive else 0:.2f} s,", f"reset {1000 * (reset - alive):.0f} ms after the last sign of life, {kind and kind.group().decode()}" if reset and alive else f"NO RESET {seen[-300:]!r}", flush=True)
