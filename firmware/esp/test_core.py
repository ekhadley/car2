"""Tests of the ESP's decisions, on this computer: python firmware/esp/test_core.py"""
import random
import sys
from pathlib import Path

from esp_core import FAULT, OFF, PASS, SWITCHING, Esp, parse, signed_line

sys.path.insert(0, str(Path(__file__).parent.parent.parent / "live"))
from esp_link import parse_line

REST = (1748, 1766)  # mV of red and green for about 0 Nm


def on(push, number=1):
    return parse(signed_line(f"{number} on {round(push * 1000)}").strip())


START = parse(signed_line("0 start").strip())
SWITCH_OFF = parse(signed_line("9 off").strip())


def run(esp, start, ms, sensor=REST, push=None, every=20):
    """One step per ms, with a push command every `every` ms unless push is None. Returns the time after it, and the state at each ms."""
    seen = []
    for i in range(ms):
        core = esp.step((start + i) * 1000, *sensor, on(push) if push is not None and i % every == 0 else None)
        seen.append((core.mode, core.push, core.black, core.white, core.relays, core.hands))
    return start + ms, seen


def passing(push=0.0):
    esp = Esp()
    esp.step(0, *REST, START)
    t, _ = run(esp, 1, 1000, push=push)
    assert esp.core.mode == PASS
    return esp, t


def test_starts_off_and_stays_off_without_commands():
    esp = Esp()
    _, seen = run(esp, 0, 1000)
    assert all(mode == OFF and not relays for mode, _, _, _, relays, _ in seen)


def test_switches_on_without_a_push_until_the_relays_settled():
    esp = Esp()
    esp.step(0, *REST, START)
    _, seen = run(esp, 1, 200, push=2.0)
    assert [s[0] for s in seen[:29]] == [SWITCHING] * 29 and seen[30][0] == PASS
    assert all(s[1] == 0 for s in seen[:29]) and all(s[4] for s in seen)


def test_does_not_switch_on_with_a_broken_sensor():
    for sensor in ((0, 1766), (1748, 0), (0, 0), (3000, 1766)):
        esp = Esp()
        esp.step(0, *sensor, START)
        _, seen = run(esp, 1, 300, sensor=sensor, push=1.0)
        assert all(not s[4] for s in seen)


def test_a_push_does_not_switch_the_relays_on():
    _, seen = run(Esp(), 0, 500, push=1.0)
    assert all(s[0] == OFF and not s[4] and s[1] == 0 for s in seen)


def test_push_is_limited_in_size_and_speed():
    esp, t = passing()
    t, seen = run(esp, t, 1500, push=3.0)
    assert abs(seen[-1][1] - 3.0) < 1e-3
    assert max(b[1] - a[1] for a, b in zip(seen, seen[1:])) < 0.0151
    t, seen = run(esp, t, 1500, push=50.0)
    assert max(s[1] for s in seen) <= 3.0
    t, seen = run(esp, t, 1500, push=-3.0)
    assert abs(seen[-1][1] + 3.0) < 1e-3
    assert max(abs(b[1] - a[1]) for a, b in zip(seen, seen[1:])) < 0.0151


def test_push_fades_when_the_laptop_goes_silent_and_the_driver_keeps_the_assist():
    esp, t = passing(2.0)
    t, seen = run(esp, t, 1000, sensor=(1848, 1666))
    gone = next(i for i, s in enumerate(seen) if s[1] == 0)
    assert 200 <= gone <= 240, gone   # 100 ms of silence, then about 130 ms of fading
    assert all(s[0] == PASS and s[4] for s in seen)
    assert abs(seen[-1][5] - 1.2) < 0.05


def test_asking_does_not_keep_an_old_push_alive_only_a_push_command_does():
    esp, t = passing(1.0)
    for i in range(1000):
        core = esp.step((t + i) * 1000, *REST, parse(signed_line("5 ask").strip()) if i % 20 == 0 else None)
    assert core.push == 0


def test_a_broken_sensor_switches_back_and_stays_back():
    esp, t = passing(1.0)
    before = (esp.core.black, esp.core.white)
    t, seen = run(esp, t, 500, sensor=(0, 1766), push=1.0)
    off = next(i for i, s in enumerate(seen) if not s[4])
    assert 8 <= off <= 11, off
    assert all((s[2], s[3]) == before for s in seen[:off])   # the last good signal until then
    t, seen = run(esp, t, 500, push=1.0)
    assert all(s[0] == FAULT and not s[4] for s in seen)
    esp.step(t * 1000, *REST, START)
    assert esp.core.mode == FAULT
    esp.step((t + 1) * 1000, *REST, SWITCH_OFF)
    esp.step((t + 2) * 1000, *REST, START)
    t, seen = run(esp, t + 3, 100, push=0.0)
    assert seen[-1][0] == PASS


def test_a_short_glitch_changes_nothing():
    esp, t = passing(0.0)
    t, seen = run(esp, t, 5, sensor=(0, 0), push=0.0)
    t, more = run(esp, t, 100, push=0.0)
    assert all(s[0] == PASS for s in seen + more)


def test_the_computer_gets_the_same_torque_as_from_the_sensor():
    esp, t = passing()
    for difference in range(-650, 651, 10):
        red, green = 1757 + difference // 2, 1757 - difference // 2
        t, _ = run(esp, t, 3, sensor=(red, green), push=0.0)
        c = esp.core
        sent = 0.21 + 0.098 * ((c.black - 204) - (c.white - 206)) / 2
        assert abs(sent - (0.00597 * (red - green) + 0.11)) < 0.026
        assert abs((c.black + c.white) - 410) <= 1


def test_outputs_stay_in_range_with_any_input():
    esp, t = passing()
    rng = random.Random(1)
    for i in range(50000):
        red = rng.randint(0, 3300)
        core = esp.step((t + i) * 1000, red, max(0, min(3300, 3434 - red + rng.randint(-400, 400))), on(rng.uniform(-5, 5)) if rng.random() < 0.05 else None)
        assert 0 <= core.black <= 255 and 0 <= core.white <= 255 and abs(core.push) <= 3.0
        if core.mode == FAULT:
            esp.step((t + i) * 1000, *REST, SWITCH_OFF)
            esp.step((t + i) * 1000, *REST, START)


def test_the_clock_may_wrap_around():
    start = (2**32 - 500_000) // 1000
    esp = Esp(start * 1000)
    esp.step(start * 1000, *REST, START)
    t, _ = run(esp, start + 1, 1500, push=1.0)
    assert esp.core.mode == PASS and abs(esp.core.push - 1.0) < 1e-3
    run(esp, t, 500)
    assert esp.core.push == 0


def test_garbled_commands_are_refused():
    good = signed_line("123 on -1500").strip()
    command = parse(good)
    assert (command.number, command.kind) == (123, 2) and abs(command.push + 1.5) < 1e-6
    rng = random.Random(2)
    for _ in range(20000):
        bad = bytearray(good)
        for _ in range(rng.randint(1, 3)):
            change = rng.randrange(3)
            if change == 0 and len(bad) > 1:
                del bad[rng.randrange(len(bad))]
            elif change == 1:
                bad[rng.randrange(len(bad))] = rng.randint(1, 255)
            else:
                bad.insert(rng.randrange(len(bad)), rng.randint(1, 255))
        found = parse(bytes(bad))
        assert found is None or (found.number, found.kind, round(found.push, 3)) == (123, 2, -1.5), bytes(bad)
    for line in (b"", b"*", b"*0000", b"hello", b"1 on 5"):
        assert parse(line) is None


def test_every_reading_reaches_the_laptop():
    esp, rng, sent, lines = Esp(), random.Random(3), [], []
    esp.step(0, *REST, START)
    for i in range(1, 2001):
        sent.append((i, rng.randint(0, 3300), rng.randint(0, 3300)))
        esp.step(i * 1000, *sent[-1][1:], on(0.0) if i % 20 == 0 else None)
        if line := esp.collect(i):
            lines.append(line)
    assert len(lines) == 100 and max(map(len, lines)) < 160
    got = [parse_line(line.rstrip(b"\n")) for line in lines]
    assert [(g.start + k, g.red[k], g.green[k]) for g in got for k in range(20)] == sent
    assert parse_line(lines[0].replace(b"r", b"x", 1).rstrip(b"\n")) is None


def test_readings_are_sent_only_while_the_laptop_talks():
    esp = Esp()
    def lines(start, ms, command=None):
        found = 0
        for i in range(start, start + ms):
            esp.step(i * 1000, *REST, command if i == start else None)
            found += esp.collect(i) is not None
        return found
    assert lines(1, 3000) == 0
    assert lines(3001, 5000, parse(signed_line("1 ask").strip())) == 50   # for one second
    assert lines(8001, 500, parse(signed_line("2 ask").strip())) == 25


if __name__ == "__main__":
    tests = [(name, test) for name, test in globals().items() if name.startswith("test_")]
    for name, test in tests:
        test()
        print("ok", name)
