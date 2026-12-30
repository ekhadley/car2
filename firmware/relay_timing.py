# Flips the relays with D23 once a second and times the contacts. COM of each board to GND. Board 1: NC to D18, NO to D19. Board 2: NC to D21, NO to D22.
from machine import Pin, mem32
from time import sleep_ms, ticks_us, ticks_diff
from array import array
BOARDS = [("board 1", 18, 19), ("board 2", 21, 22)]
WINDOW = 40000
coil = Pin(23, Pin.OUT, value=0)
for _, nc, no in BOARDS:
    Pin(nc, Pin.IN, Pin.PULL_UP)
    Pin(no, Pin.IN, Pin.PULL_UP)
MASK = 1 << 18 | 1 << 19 | 1 << 21 | 1 << 22
times, states = array("i", [0] * 400), array("i", [0] * 400)

def record(value):
    last = mem32[0x3FF4403C] & MASK
    times[0], states[0] = 0, last
    n = 1
    slowest = 0
    coil.value(value)
    start = before = ticks_us()
    while True:
        now = ticks_us()
        state = mem32[0x3FF4403C] & MASK
        slowest = max(slowest, ticks_diff(now, before))
        before = now
        if state != last and n < 400:
            times[n], states[n] = ticks_diff(now, start), state
            last = state
            n += 1
        if ticks_diff(now, start) > WINDOW:
            return n, slowest

def report(name, old, new, n, slowest, value):
    closed = lambda i, pin: not states[i] >> pin & 1
    if not closed(0, old) or closed(0, new) or not closed(n - 1, new) or closed(n - 1, old):
        print(name, "ON " if value else "off", "no clean switch: starts", closed(0, old), closed(0, new), "ends", closed(n - 1, old), closed(n - 1, new), "(old, new contact closed)")
        return
    opened = next(times[i] for i in range(n) if not closed(i, old))
    arrived = next(times[i] for i in range(n) if closed(i, new))
    settled = max(times[i] for i in range(1, n) if closed(i, new) != closed(i - 1, new))
    last_old = max(times[i] for i in range(1, n) if closed(i, old) != closed(i - 1, old))
    print("%s %s old contact opens %.2f ms, new one touches %.2f, settled %.2f, gap %.2f, longest to settle %.2f, reads every %.2f ms or less" % (name, "ON " if value else "off", opened / 1000, arrived / 1000, settled / 1000, (arrived - last_old) / 1000, (settled - opened) / 1000, slowest / 1000))

value = 0
sleep_ms(500)
while True:
    value = 1 - value
    n, slowest = record(value)
    for name, nc, no in BOARDS:
        report(name, nc if value else no, no if value else nc, n, slowest, value)
    sleep_ms(1000)
