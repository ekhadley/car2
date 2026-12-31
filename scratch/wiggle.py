"""Find a loose wire in the steering box, with the CAR OFF: python scratch/wiggle.py on Gale, with the ESP32's USB plugged in. Open http://gale:7441, wiggle things, and watch.

It runs its own program on the ESP32 without changing the one that is installed. The page shows both wires, counts every break and lists it with its length. Gale beeps at each one, high for white (or green) and low for black (or red).

Two tests, chosen on the page:
- "box to computer": the relays are on. D25 and D26 are inputs with a weak pull-up, and the computer's 1k to ground holds them low. A break lets them go high. This covers the COM terminals, the relays' switched contacts, and the white and black wires up to the computer. It can't see a short to ground.
- "through the relays": the relays are at rest, as in normal driving. It needs a 10k resistor from D32 to green and one from D33 to red, at the NC terminals. D34 and D35 measure those wires. This adds the relays' resting contacts and the NC terminals, and it can tell a break from a short. It doesn't cover the wires from the sensor to the box.

When this stops, the ESP32 lets go of the relays within a second and restarts its installed program at the next power-up. Don't start the engine while this runs: the computer would hear the ESP32 and not the sensor.
"""
import glob
import json
import math
import struct
import subprocess
import threading
import time
import wave
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import serial

PORT = 7441
ESP_CODE = r'''
import gc, select, sys, time
from machine import ADC, Pin, mem32
gc.enable()  # the installed program turns it off
relays = Pin(23, Pin.OUT, value=0)
for reg in (0x3FF48484, 0x3FF48488):
    mem32[reg] = 0
white, black = Pin(25, Pin.IN, Pin.PULL_UP), Pin(26, Pin.IN, Pin.PULL_UP)
feeds = Pin(32, Pin.OUT, value=0), Pin(33, Pin.OUT, value=0)
green, red = ADC(Pin(34), atten=ADC.ATTN_2_5DB), ADC(Pin(35), atten=ADC.ATTN_2_5DB)
poll = select.poll()
poll.register(sys.stdin, select.POLLIN)

def computer_side():
    a, b = white.value, black.value
    x = y = n = 0
    end = time.ticks_add(time.ticks_us(), 50000)
    while time.ticks_diff(end, time.ticks_us()) > 0:
        for _ in range(50):
            x += a(); y += b()
        n += 50
    print("a", x, y, n)

def through_relays():
    lows, highs = [9999, 9999], [0, 0]
    end = time.ticks_add(time.ticks_us(), 50000)
    while time.ticks_diff(end, time.ticks_us()) > 0:
        for i, pin in ((0, green), (1, red)):
            v = pin.read_uv() // 1000
            if v < lows[i]: lows[i] = v
            if v > highs[i]: highs[i] = v
    print("b", lows[0], highs[0], lows[1], highs[1])

mode, last = "", time.ticks_ms()
try:
    while time.ticks_diff(time.ticks_ms(), last) < 1000:
        while poll.poll(0):
            letter = sys.stdin.read(1)
            if letter in "ab":
                last = time.ticks_ms()
                if letter != mode:
                    mode = letter
                    relays.value(mode == "a")
                    for pin in feeds: pin.value(mode == "b")
                    time.sleep_ms(100)
        gc.collect()
        if mode == "a": computer_side()
        elif mode == "b": through_relays()
finally:
    relays.value(0)
    for pin in feeds: pin.value(0)
'''
OPEN_MV, SHORT_MV = 500, 110  # at D34 and D35. Calculated: 185 when connected, 1120 when open, 0 when shorted. The converter reads about 80 at 0
NAMES = {"a": ("white", "black"), "b": ("green to white", "red to black")}

state = {"mode": "a", "wires": ["waiting", "waiting"], "detail": ["", ""], "counts": [0, 0], "events": [], "seen": 0.0, "error": ""}
lock = threading.Lock()


def make_beeps():
    for i, pitch in enumerate((1500, 500)):
        with wave.open(f"/tmp/wiggle_{i}.wav", "wb") as f:
            f.setparams((1, 2, 44100, 0, "NONE", ""))
            f.writeframes(b"".join(struct.pack("<h", int(20000 * math.sin(2 * math.pi * pitch * k / 44100))) for k in range(6600)))


def beep(i):
    subprocess.Popen(["pw-play", f"/tmp/wiggle_{i}.wav"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def judge(words):
    """For both wires: its state, how long it was open in this report in ms, and a text."""
    if words[0] == "a":
        n = int(words[3])
        return [("ok" if x == 0 else "open", 50 * x / n, "") for x in (int(words[1]), int(words[2]))]
    result = []
    for low, high in ((int(words[1]), int(words[2])), (int(words[3]), int(words[4]))):
        what = "open" if high > OPEN_MV else "shorted" if low < SHORT_MV else "ok"
        result.append((what, 0 if what == "ok" else 50, f"{low} to {high} mV"))
    return result


def start_esp():
    esp = serial.Serial(glob.glob("/dev/serial/by-id/*CP2102*")[0], 115200, timeout=1)
    esp.dtr = False
    esp.rts = True  # restart the ESP
    time.sleep(0.1)
    esp.rts = False
    time.sleep(2)
    esp.reset_input_buffer()  # what an earlier run left behind
    esp.write(b"\r\x03\x03")  # stops the installed program
    time.sleep(0.5)
    esp.write(b"\x01")
    time.sleep(0.3)
    answer = esp.read(esp.in_waiting)
    assert b"raw REPL" in answer, f"the ESP didn't stop its program: {answer[-200:]}"
    for k in range(0, len(ESP_CODE), 128):
        esp.write(ESP_CODE[k:k + 128].encode())
        time.sleep(0.02)
    esp.write(b"\x04a")
    assert esp.read(2) == b"OK", "the ESP didn't take the program"
    return esp


def keep_alive(esp):
    while True:
        esp.write(state["mode"].encode())
        time.sleep(0.2)


def follow(esp):
    bad_before, settled = [False, False], time.time() + 1
    mode = "a"
    while True:
        line = esp.readline().decode(errors="replace").strip()
        words = line.split()
        if not words or words[0] not in NAMES or len(words) != {"a": 4, "b": 5}[words[0]]:
            state["error"] = f"the ESP said: {line!r}"
            print(time.strftime("%H:%M:%S"), state["error"], flush=True)
            assert line, "the ESP went quiet"
            continue
        if words[0] != mode:
            mode, settled = words[0], time.time() + 1
        with lock:
            state["seen"] = time.time()
            for i, (what, length, detail) in enumerate(judge(words)):
                state["wires"][i], state["detail"][i] = what, detail
                bad = what != "ok"
                if time.time() < settled:
                    bad_before[i] = bad
                    continue
                if bad and not bad_before[i]:
                    state["counts"][i] += 1
                    state["events"].insert(0, {"time": time.strftime("%H:%M:%S"), "wire": i, "name": NAMES[mode][i], "what": what, "ms": 0})
                    print(state["events"][0], flush=True)
                    beep(i)
                if bad:
                    event = next((e for e in state["events"] if e["wire"] == i), None)
                    if event:
                        event["ms"] = round(event["ms"] + length, 2)
                bad_before[i] = bad


PAGE = """<!doctype html><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1"><title>Wiggle test</title>
<style>
body { margin: 0; padding: 12px; background: #14171c; color: #e8eaed; font: 18px/1.4 system-ui, sans-serif; }
.wires { display: grid; grid-template-columns: 1fr 1fr; gap: 12px; }
.wire { border-radius: 12px; padding: 18px 8px; text-align: center; background: #1f242c; border: 4px solid #3a424e; }
.wire.ok { background: #14532d; border-color: #7ddc8a; } .wire.open, .wire.shorted { background: #b3261e; border-color: #ffb4ab; }
.name { font-size: 20px; } .what { font-size: 34px; font-weight: 700; } .count { font-size: 18px; }
button { font: inherit; color: inherit; background: #2b323d; border: 2px solid #3a424e; border-radius: 10px; padding: 12px; margin: 12px 8px 0 0; }
button.on { border-color: #5cc8ff; } .dim { color: #a3adba; } .bad { color: #ff7b72; font-weight: 700; } td { padding: 3px 14px 3px 0; }
</style>
<div id="gone" class="bad"></div>
<div class="wires"><div id="w0" class="wire"></div><div id="w1" class="wire"></div></div>
<button id="a" onclick="send('a')">Box to computer</button><button id="b" onclick="send('b')">Through the relays</button><button onclick="send('clear')">Clear</button>
<p class="dim" id="help"></p><table id="events"></table>
<script>
const names = { a: ["White", "Black"], b: ["Green to white", "Red to black"] }
const help = { a: "Relays on. Covers the COM terminals and the white and black wires up to the computer.", b: "Relays at rest. Needs 10k from D32 to green and 10k from D33 to red. Covers NC, the relay contacts, COM, white and black." }
const send = what => fetch("/" + what, { method: "POST" })
const flash = [0, 0], before = [0, 0]
async function update() {
    try {
        const s = await (await fetch("/state")).json()
        document.getElementById("gone").textContent = s.age > 1.5 ? "No news from the ESP for " + s.age.toFixed(0) + " s" : ""
        for (const i of [0, 1]) {
            if (s.counts[i] > before[i]) flash[i] = Date.now() + 700
            before[i] = s.counts[i]
            const what = s.wires[i] === "ok" && Date.now() < flash[i] ? "open" : s.wires[i]
            document.getElementById("w" + i).className = "wire " + what
            document.getElementById("w" + i).innerHTML = `<div class="name">${names[s.mode][i]}</div><div class="what">${what === "ok" ? "OK" : what === "open" ? "BREAK" : what.toUpperCase()}</div><div class="count">${s.counts[i]} breaks</div><div class="dim">${s.detail[i]}</div>`
        }
        for (const m of ["a", "b"]) document.getElementById(m).className = s.mode === m ? "on" : ""
        document.getElementById("help").textContent = help[s.mode]
        document.getElementById("events").innerHTML = s.events.map(e => `<tr><td>${e.time}</td><td>${e.name}</td><td>${e.what}</td><td>${e.ms} ms</td></tr>`).join("")
    } catch (error) { document.getElementById("gone").textContent = "No connection to Gale: " + error }
    setTimeout(update, 100)
}
update()
</script>"""


class Handler(BaseHTTPRequestHandler):
    def answer(self, body, kind):
        self.send_response(200)
        self.send_header("Content-Type", kind)
        self.end_headers()
        self.wfile.write(body.encode())

    def do_GET(self):
        if self.path == "/state":
            with lock:
                self.answer(json.dumps(state | {"events": state["events"][:30], "age": time.time() - state["seen"]}), "application/json")
        else:
            self.answer(PAGE, "text/html; charset=utf-8")

    def do_POST(self):
        what = self.path[1:]
        assert what in ("a", "b", "clear"), what
        with lock:
            state["counts"], state["events"] = [0, 0], []
            if what != "clear":
                state["mode"] = what
        self.answer("ok", "text/plain")

    def log_message(self, *args):
        pass


if __name__ == "__main__":
    make_beeps()
    esp = start_esp()
    server = ThreadingHTTPServer(("0.0.0.0", PORT), Handler)
    for work in (server.serve_forever, lambda: keep_alive(esp)):
        threading.Thread(target=work, daemon=True).start()
    print(f"http://gale:{PORT}", flush=True)
    follow(esp)
