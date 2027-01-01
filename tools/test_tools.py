"""Tests of the tools and of how drive.py reads the camera, without the car or Gale: python tools/test_tools.py"""
import json
import sys

import numpy as np

import bench
import can_adapter
import car
import drive
import logs
import pilot
import plug
import start
import steer
import web
import wheel
from esp_link import parse_line
from recorder import Events
from start import busy, problems

sys.path.insert(0, str(logs.PROJECT / "firmware/esp"))
import esp_core


def test_the_recorder_knows_which_device_went_away():
    events = Events({"2-2": "CAN adapter"})
    def kernel(text):
        return events.read({"SYSLOG_IDENTIFIER": "kernel", "MESSAGE": text})
    assert kernel("usb 2-1: New USB device found, idVendor=046d, idProduct=0894, bcdDevice= 0.19") == ("usb", "camera connected at 2-1", None)
    assert kernel("usb 2-1: USB disconnect, device number 26") == ("usb", "camera gone from 2-1", "camera")
    assert kernel("usb 2-2: USB disconnect, device number 20")[2] == "CAN adapter"
    assert kernel("usb 2-1: device descriptor read/64, error -71")[0] == "usb"
    assert kernel("usb 2-1: Product: 1080P Pro Stream") is None
    assert events.read({"SYSLOG_IDENTIFIER": "systemd-logind", "MESSAGE": "Lid closed."})[0] == "sleep"
    assert events.read({"SYSLOG_IDENTIFIER": "python", "_SYSTEMD_USER_UNIT": "car-drive.service", "MESSAGE": "10:43:09 steering"})[0] == "program"
    assert events.read({"SYSLOG_IDENTIFIER": "tailscaled", "MESSAGE": "health error"}) is None
    assert events.read({"SYSLOG_IDENTIFIER": "x", "MESSAGE": [1, 2]}) is None   # journalctl gives bytes like that


def test_a_shaken_model_holds_an_angle():
    """The controller has to reach the angle on the saved model, whichever way it goes."""
    models = [(np.array(p), b, s) for p, b, s in json.loads(bench.MODEL.read_text())["models"]]
    bench.seed(0)
    for size in (5.0, -5.0):
        wanted = np.repeat([0.0, size], (60, 200))
        angles, targets = bench.drive(wanted, *models[0][:2], 6.0, models[0][2])
        assert abs(angles[-50:].mean() - size) < 1.5, angles[-50:].mean()
        assert abs(targets[-1] - size) < 0.05


def test_a_stronger_push_moves_the_model_further():
    models = json.loads(bench.MODEL.read_text())["models"]
    p, bias, _ = models[0]
    reached = []
    for push in (0.5, 1.0, 1.5, 2.0):
        state = (0.0,) * 7
        for _ in range(100):
            state = bench.move(state, push, np.array(p), bias, 0.0, 15.0, 0.4, wheel.PUSHES, bench.HELPS)
        reached.append(state[0])
    assert reached == sorted(reached) and reached[0] < 1 and reached[-1] > 10, reached


def test_overshoot_is_measured_past_each_new_angle():
    wanted = np.array([0.0] * 5 + [5.0] * 5 + [-5.0] * 5)
    angles = np.array([0.0] * 5 + [0, 3, 7, 6, 5] + [5, 0, -5, -6, -5])
    assert bench.overshoot(angles, wanted) == [2.0, 1.0]


def test_messages_are_decoded_as_drive_py_does():
    d = logs.Drive.__new__(logs.Drive)
    d.t, d.columns, d.messages = np.array([0.0, 10.0]), {"speed": np.array([0.0, 0.0])}, {"024": [(i / 100, "0200000000000000") for i in range(1000)]}
    t, rate = d.yaw()
    assert len(t) == 1000 and abs(rate).max() == 0


def test_it_is_not_restarted_while_the_car_moves_or_it_steers():
    state = {"error": "", "source": {"test": ""}, "speed": 0.0, "mode": "pass"}
    assert busy(None) == busy(state) == busy(state | {"speed": None}) == ""
    assert busy(state | {"speed": 5.0}) == "the car moves, at 11 mph"
    assert "angle" in busy(state | {"mode": "angle"})
    assert busy(state | {"speed": 5.0, "source": {"test": "drive_x"}}) == ""


def test_problems_are_named():
    state = {"error": "", "mode": "off", "missing": [], "warning": False, "esp": "off", "picture": {"rate": 20.0}}
    assert problems(state, ["camera", "car", "esp"]) == []
    assert problems(None, []) == ["drive.py does not answer"]
    assert problems({"error": "", "source": {"test": ""}}, ["car", "esp"]) == ["drive.py is still starting"]
    assert len(problems(state | {"missing": ["025"], "warning": True, "picture": {}, "esp": "fault"}, ["camera"])) == 4


ALL = set(start.LINKS)
RUNS = {"error": "", "source": {"test": ""}, "mode": "off", "why": "", "missing": [], "warning": False, "esp": "off", "speed": 0.0, "hands": 0.1, "picture": {"rate": 20.0}}
PASSES = RUNS | {"mode": "pass", "esp": "pass"}


def plugged(*steps):
    """What plug.py does and says when these things are so, each (seconds since the step before, devices, what drive.py shows)."""
    p, now, found = plug.Plug(), 1000.0, []
    for seconds, here, s in steps:
        now += seconds
        found.append(p.step(now, here, False, s))
    return found


def test_plugging_in_starts_it_and_waits_for_the_engine():
    off = RUNS | {"missing": ["025"], "speed": None, "hands": None}
    assert plugged((0, set(), None), (9999, set(), None), (0, {"camera"}, None), (1, ALL, None), (1, ALL, None), (2, ALL, off), (600, ALL, off), (1, ALL, RUNS), (0.3, ALL, RUNS), (1, ALL, PASSES)) == \
        [(None, "idle"), (None, "idle"), (None, "ESP"), ("start", "starting"), (None, "starting"), (None, "engine"), (None, "engine"), ("pass", "switching"), (None, "switching"), (None, "ready")]


def test_it_switches_on_only_with_a_calm_wheel_and_first_at_a_standstill():
    assert plugged((0, ALL, RUNS | {"speed": 5.0})) == [(None, "standstill")]
    assert plugged((0, ALL, RUNS | {"hands": 1.5})) == [(None, "hands")]
    assert plugged((0, ALL, RUNS | {"warning": True})) == [(None, "fault")]


def test_a_dropout_while_driving_brings_everything_back_while_moving():
    moving, failed = PASSES | {"speed": 25.0}, PASSES | {"speed": 25.0, "error": "the camera stopped"}
    again = RUNS | {"speed": 25.0}
    assert plugged((0, ALL, moving), (1, set(), failed), (60, set(), failed), (1, ALL, failed), (2, ALL, None), (1, ALL, again | {"hands": 1.5}), (1, ALL, again), (1, ALL, moving)) == \
        [(None, "ready"), (None, "unplugged"), (None, "unplugged"), ("start", "starting"), (None, "starting"), (None, "hands"), ("pass", "switching"), (None, "ready")]


def test_unplugging_the_parked_car_ends_it():
    failed = PASSES | {"error": "write failed"}
    assert plugged((0, ALL, PASSES), (1, set(), failed), (plug.GONE_PARKED - 1, set(), failed), (2, set(), failed)) == [(None, "ready"), (None, "gone"), (None, "gone"), ("end", "idle")]
    assert plugged((0, ALL, PASSES), (1, set(), failed), (2, ALL, failed))[-1] == ("start", "starting")   # plugged in again at once
    assert plugged((0, ALL, PASSES | {"speed": 20.0}), (1, set(), None), (plug.GONE_MOVING + 1, set(), None))[-1] == ("end", "idle")


def test_switched_off_by_hand_or_by_a_fault_stays_off_until_the_car_was_off():
    for why, how in (("", "switched off"), ("the car reports a steering fault: 0x394 is 00", "fault")):
        off = RUNS | {"why": why}
        assert plugged((0, ALL, PASSES), (1, ALL, off), (60, ALL, off), (1, ALL, None), (1, ALL, off | {"why": ""}), (60, ALL, off | {"missing": list(car.MOST_AGE)}), (60, ALL, off)) == \
            [(None, "ready"), (None, how), (None, how), (None, "starting"), (None, "switched off"), (None, "engine off"), ("pass", "switching")]
        assert plugged((0, ALL, PASSES), (1, ALL, off | {"missing": ["025"]}), (60, ALL, off))[-1] == (None, how)   # one message that is late is not enough
    assert plugged((0, ALL, PASSES), (1, ALL, RUNS | {"why": "the ESP restarted by itself"}))[-1] == ("pass", "switching")


def test_it_notices_when_the_steering_ended_by_itself():
    steers = PASSES | {"mode": "lane", "speed": 25.0}
    for here, after in ((ALL, steers | {"error": "x"}), (ALL, None), (ALL, {"error": "failed", "source": {"test": ""}}), (set(), steers | {"error": "x"})):
        p = plug.Plug()
        p.step(0, ALL, False, steers)
        assert not p.lost
        p.step(1, here, False, after)
        assert p.lost
        p.step(2, here, False, after)
        assert not p.lost   # said once
    p = plug.Plug()
    p.step(0, ALL, False, PASSES)
    p.step(1, ALL, False, None)
    assert not p.lost   # it only passed the driver's push through


def test_without_the_engine_it_is_not_ready():
    assert plugged((0, ALL, PASSES), (1, ALL, PASSES | {"missing": ["025"]}), (9, ALL, PASSES | {"missing": list(car.MOST_AGE)}), (9, ALL, PASSES)) == [(None, "ready"), (None, "engine off"), (None, "engine off"), (None, "ready")]


def test_when_the_lane_is_lost_the_push_only_shrinks():
    """The pilot and the ESP's core.c together. The wheel doesn't move, and the wanted angle changed just before the lane was lost."""
    for before, last, ticks in ((0.0, 8.0, 6), (1.0, -3.0, 2), (0.0, -8.0, 6), (3.0, 3.5, 100)):
        esp, p, c, now = esp_core.Esp(), pilot.Pilot("pass"), car.Car(), 0.0
        c.update("394", bytes(2), 1e9); c.update("3BC", bytes(8), 1e9); c.update("224", bytes(8), 1e9); c.update("260", bytes(8), 1e9)
        c.update("0B4", bytes(5) + round(25 * 360).to_bytes(2, "big") + bytes(1), 1e9)
        raw = round((before + car.STRAIGHT) / 0.1)
        steps, tenths = divmod(raw + 7, 15)
        c.update("025", (steps & 0xFFF).to_bytes(2, "big") + bytes(2) + bytes([((tenths - 7) & 0xF) << 4, 0]), 1e9)
        assert abs(c.angle - before) < 0.01
        p.request("lane", now)
        wanted = [before] * 150 + [last] * ticks + [None] * 45
        esp.step(0, 1748, 1766, esp_core.parse(b"1 start 0*" + esp_core.signed_line("1 start 0").strip()[-4:]))
        for ms in range(1, 100):
            esp.step(ms * 1000, 1748, 1766)
        pushes = []
        for i, angle in enumerate(wanted):
            status = parse_line(esp.status().strip())
            kind, push = p.tick(now, bench.DT, c, status, now, angle)
            command = esp_core.parse(esp_core.signed_line(f"{i + 2} {kind} {round(push * 1000)}").strip())
            for k in range(20):
                ms += 1
                esp.step(ms * 1000, 1748, 1766, command if k == 5 else None)
                if angle is None and (i > 150 + ticks or k >= 5):   # from when the ESP heard of it
                    pushes.append(esp.core.push)
            now += bench.DT
        sign = np.sign(pushes[0])
        size = sign * np.array(pushes)
        assert size[0] > 0.3 and size.min() >= 0 and np.diff(size).max() < 1e-6 and size[-1] == 0, (before, last, size[::20])
        assert size[200] > 0.4 * size[0], "it should fade, and not end at once"


def test_it_says_when_it_keeps_failing_and_leaves_a_recorded_drive_alone():
    failed = RUNS | {"error": "the ESP does not answer"}
    found = plugged(*[(plug.RETRY + 1, ALL, failed)] * 6, (1, ALL, failed))
    assert found[:6] == [("start", "starting")] * 6 and found[6] == (None, "failing")
    assert plugged((0, ALL, failed | {"source": {"test": "drive_x"}})) == [(None, "recorded")]


def test_held_it_starts_nothing_until_the_cable_was_out():
    p = plug.Plug()
    p.held = True
    assert [p.step(now, here, False, None) for now, here in ((0, ALL), (99, ALL), (100, set()), (106, set()))] == [(None, "held"), (None, "held"), (None, "gone"), ("end", "idle")]


def test_it_sleeps_with_the_lid_closed_but_not_right_after_waking_up():
    lid = plug.Lid(100.0)
    assert lid.block(0, 100.0, False, False)        # the lid is open
    assert not lid.block(1, 100.0, True, False)     # closed
    assert lid.block(2, 700.0, True, False)         # it slept for 10 minutes and woke up
    assert lid.block(2 + plug.SETTLE - 1, 700.0, True, False)
    assert not lid.block(2 + plug.SETTLE + 1, 700.0, True, False)   # nothing came
    assert lid.block(60, 900.0, True, False) and lid.block(61, 900.0, True, True) and lid.block(999, 900.0, True, True)   # the cable came
    assert not lid.block(1000, 900.0, True, False)   # and went


def test_every_sentence_has_its_sound():
    assert {path.stem for path in plug.VOICE.glob("*.wav")} == {name.replace(" ", "_") for name in plug.PHRASES} | {"chime"}


def test_the_dashboard_answers_only_this_computer_and_the_tailnet():
    assert web.allowed("127.0.0.1") and web.allowed("100.92.194.7")
    assert not any(map(web.allowed, ("192.168.1.5", "10.0.0.2", "8.8.8.8")))


def test_the_wheel_learns_what_a_heavier_wheel_needs():
    p, bias, shake = json.loads(bench.MODEL.read_text())["models"][0]
    p = np.array(p)
    p[4] = 0.13   # pulls back to the center as at 55 mph
    wanted = 1.5 * np.sin(np.arange(6000) * bench.DT * 2 * np.pi / 6)
    bench.seed(0)
    controller = wheel.Wheel(3.0, {"spring": [0.0] * 6, "friction": 0.0, "pull": 0.0})
    angles, _ = bench.drive(wanted, p, bias, 25.0, shake, controller=controller)
    off = np.abs(angles - wanted)
    assert off[-1500:].mean() < 0.6 * off[:1500].mean(), (off[:1500].mean(), off[-1500:].mean())
    again = wheel.Wheel(3.0, json.loads(json.dumps(controller.learned.values())))   # as it is kept in learned.json
    assert again.learned.values() == controller.learned.values()


def test_shaking_makes_it_push_less_against_friction():
    controller = wheel.Wheel(3.0, {"spring": [0.0] * 6, "friction": 0.2, "pull": 0.0})
    for i in range(500):
        controller.push(0.0, 2 * np.sin(i * bench.DT * 2 * np.pi * 1.5), 0.0, 10.0, bench.DT)
    assert controller.learned.friction[1] < 0.05 and controller.learned.friction[4] == 0.2   # only at that speed


def test_it_learns_what_frees_the_wheel_from_a_wrong_start():
    for start in (0.0, 0.4):
        learned = wheel.Learned([start * 0.5] * 6, start, 0.0)
        for i in range(300):
            way, angle = (-1) ** i, 1.5 * np.sin(i)
            learned.broke_free(0.13 * angle + 0.3 * way + 0.1, angle, way, 25.0)
        assert abs(learned.friction[4] - 0.3) < 0.02 and abs(learned.spring[4] - 0.13) < 0.02 and abs(learned.pull - 0.1) < 0.02, learned.values()


def test_it_says_which_learned_value_is_at_its_limit():
    learned = wheel.Learned([0.1] * 6, [0.1] * 4 + [wheel.MOST["friction"]] * 2, 0.0)
    assert learned.at_limit(25.0) == ["friction"] and learned.at_limit(14.0) == []


def test_the_place_in_the_lane_is_learned_from_the_driver():
    place = steer.Place(0.3)
    seen = {"state": "both", "offset": 0.1, "curvature": 0.0}
    for i in range(20 * 300):
        place.update(i / 20, seen, 25.0, "driver")
    assert abs(place.aim - 0.1) < 0.02 and place.bend == 0
    place.update(301.0, seen | {"offset": -0.2}, 25.0, "program")
    assert place.bend > 0 and place.angle(25.0) > 0   # too far left: it steers to the right
    before = place.aim, place.bend
    place.update(301.1, seen | {"state": "left"}, 25.0, "driver")
    place.update(301.2, seen, 5.0, "driver")
    assert (place.aim, place.bend) == before   # not with one line, and not when slow


def test_damaged_messages_are_left_out():
    seven = b"00" * 6 + b"12"
    assert can_adapter.parse(b"t0B47" + seven) == ("0B4", seven.decode())
    assert can_adapter.parse(b"t0B47" + seven + b"34") is None and can_adapter.parse(b"t0B47" + seven[2:]) is None   # a byte too many or too few
    assert can_adapter.parse(b"72B") is None and can_adapter.parse(b"") is None   # the first one stopped the program at 60 mph on 2026-12-31
    assert can_adapter.parse(b"T1234567810F") == ("12345678", "0F")


def test_a_stuck_exposure_is_corrected():
    assert drive.better_exposure(120, 12) is None
    assert drive.better_exposure(50, 5) is None   # facing the low sun, and good enough
    assert drive.better_exposure(10, 330) is None   # night
    assert 15 < drive.better_exposure(28, 3) < 30   # as it was stuck on 2026-12-31
    assert 10 < drive.better_exposure(173, 26) < 20
    assert drive.better_exposure(250, 3) == 3 and drive.better_exposure(1, 100) == drive.LONG_EXPOSURE


def camera_sends(*jpegs):
    """What drive.py makes of these pictures from ffmpeg."""
    stream = b"".join(b"--ffmpeg\r\nContent-type: image/jpeg\r\nContent-length: %d\r\n\r\n%s\r\n" % (len(jpeg), jpeg) for jpeg in jpegs)
    return drive.pictures([sys.executable, "-c", f"import sys; sys.stdout.buffer.write({stream!r})"])


def test_an_empty_picture_is_left_out():
    assert list(camera_sends(b"one", b"", b"two\r\n", b"", b"", b"three")) == [b"one", b"two\r\n", b"three"]


def test_only_empty_pictures_are_an_error():
    found = camera_sends(b"one", *[b""] * drive.MOST_EMPTY)
    assert next(found) == b"one"
    try:
        next(found)
    except AssertionError as error:
        assert "empty pictures in a row" in str(error)
    else:
        raise AssertionError("it did not give up on the camera")


if __name__ == "__main__":
    for name, test in list(globals().items()):
        if name.startswith("test_"):
            test()
            print("ok", name)
