"""Tests of the tools and of how drive.py reads the camera, without the car or Gale: python tools/test_tools.py"""
import json
import sys

import numpy as np

import bench
import drive
import logs
import steer
import wheel
from recorder import Events
from start import busy, problems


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
        state = (0.0,) * 6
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
    learned = wheel.Learned([0.0] * 6, 0.2, 0.0)
    for _ in range(300):
        learned.update(1.0, 2.0, 0.5, 2 * wheel.SHAKING, 14.0, bench.DT)
    assert learned.friction < 0.05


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
