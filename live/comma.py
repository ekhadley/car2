"""openpilot's driving model: what it sees and how it would steer. drive.py uses it live. By itself this file runs it on a recorded drive and saves the result:

python live/comma.py data/DRIVE.mkv                      writes data/DRIVE.comma.npz
python live/comma.py data/DRIVE.mkv --start 400 --end 500 --out /tmp/x.npz

The model is openpilot 1.0's small one, from github.com/commaai/openpilot, openpilot/selfdrive/modeld/models/driving_supercombo.onnx (MIT license).
Copy it to models/openpilot_1.0_small.onnx. It needs only video: 20 pictures per second, and where the camera points, which comes from DRIVE.aim.json.

Everything is in the car's frame as openpilot has it: x forward, y right, z down, in meters from the camera, and right is positive for curves too.
    t                       seconds into the video, one per model step
    lines, line_prob        y and z of 4 lane lines at the distances X, and how likely each is there. 1 and 2 are the car's own lane
    edges, edge_std         y and z of the 2 road edges, and the model's uncertainty in meters
    path, yaw, yaw_rate     where it would drive, at the times T
    speed                   its estimate from the video, m/s
    accel                   the sideways acceleration it asks for, m/s^2. Divided by speed squared this is the curvature
    motion                  how the camera moved: 3 speeds and 3 turn rates. Shows where the camera points when driving straight
"""
import argparse
import base64
import collections
import io
import json
import pickle
import time
from pathlib import Path

import cv2
import numpy as np
import onnxruntime as ort
import openvino

import steer
import track

MODEL = "models/openpilot_1.0_small.onnx"
RATE = 20
X = 192 * (np.arange(33) / 32) ** 2
T = 10 * (np.arange(33) / 32) ** 2
SIZE = (512, 256)
VIEWS = {"narrow": (910, 47.6), "wide": (455, 151.8)}   # focal length and horizon row of the two pictures that the model takes
CAMERA = np.array([[track.FOCAL, 0, 640], [0, track.FOCAL, 360], [0, 0, 1.0]])
ort.set_default_logger_severity(3)   # or it warns at each start that a small speedup is not possible
STEER_DELAY = 0.2 + 0.075   # seconds from picture to effect. Guess for the car, plus what openpilot adds for the model
WARM_UP = 2.0     # seconds of video before it may steer. The model looks back that far
UNSURE = 0.2      # below this it is not sure that a line is there. The model steers without lines too, and openpilot itself never stops for that
GIVE_UP = 4.0     # seconds unsure of both lines after which it stops steering. In 30 minutes of driving on 2026-12-22 and 25, that happened twice. Both are Claude's choice


class Slices(pickle.Unpickler):
    """The model file stores where each output is as a pickle. This reads only slices, so the file can't run code."""

    def find_class(self, module, name):
        assert (module, name) in (("builtins", "slice"), ("__builtin__", "slice")), f"unexpected {module}.{name} in the model file"
        return slice


def output_slices(metadata):
    return Slices(io.BytesIO(base64.b64decode(metadata["output_slices"]))).load()


def camera_from_road(shift):
    """Turns a direction in the car's frame (right, down, forward) into the camera's."""
    right, down, _ = np.linalg.inv(CAMERA) @ (track.CENTER_X + shift[0], track.HORIZON + shift[1], 1)
    yaw = np.arctan(right)
    pitch = np.arctan(down * np.cos(yaw))
    turn = np.array([[np.cos(yaw), 0, np.sin(yaw)], [0, 1, 0], [-np.sin(yaw), 0, np.cos(yaw)]])
    tilt = np.array([[1, 0, 0], [0, np.cos(pitch), np.sin(pitch)], [0, -np.sin(pitch), np.cos(pitch)]])
    return turn @ tilt


def warps(shift):
    """For each of the two pictures, the matrix from its pixels to the camera's."""
    road = camera_from_road(shift)
    return [CAMERA @ road @ np.linalg.inv([[focal, 0, SIZE[0] / 2], [0, focal, horizon], [0, 0, 1]]) for focal, horizon in VIEWS.values()]


def prepare(frame, matrices):
    """The model's two pictures, each as 6 half-size planes of brightness and color."""
    out = []
    for matrix in matrices:
        view = cv2.warpPerspective(frame, matrix, SIZE, flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP, borderMode=cv2.BORDER_REPLICATE)
        yuv = cv2.cvtColor(view, cv2.COLOR_BGR2YUV_I420)
        y, (u, v) = yuv[:SIZE[1]], yuv[SIZE[1]:].reshape(2, SIZE[1] // 2, SIZE[0] // 2)
        out.append(np.stack([y[0::2, 0::2], y[1::2, 0::2], y[0::2, 1::2], y[1::2, 1::2], u, v]))
    return np.stack(out)


def load_for_laptop():
    """The model on the processor, for Gale. Returns what Model needs."""
    core = openvino.Core()
    network = core.compile_model(core.read_model(MODEL), "CPU", {"PERFORMANCE_HINT": "LATENCY", "INFERENCE_NUM_THREADS": 4})   # 8 ms on Gale. Left to choose, it takes 17
    details = ort.InferenceSession(MODEL, providers=["CPUExecutionProvider"])   # only for the names, and the list of what is where in the output
    names = [next(out.name for out in details.get_outputs() if out.name in port.names) for port in network.outputs]
    return lambda inputs: dict(zip(names, network(inputs).to_tuple())), details


def load_for_graphics_card():
    session = ort.InferenceSession(MODEL, providers=["CUDAExecutionProvider", "CPUExecutionProvider"])
    print("running on", session.get_providers()[0])
    names = [out.name for out in session.get_outputs()]
    return lambda inputs: dict(zip(names, session.run(names, inputs))), session


class Model:
    """Give it 20 pictures a second, in order. It remembers the last seconds, so a new place in a video needs a new one."""

    def __init__(self, loaded, shift):
        self.run, details = loaded
        self.where = output_slices(details.get_modelmeta().custom_metadata_map)
        self.inputs = {i.name: np.zeros(i.shape, np.uint8 if i.name == "state_img_q" else np.float32) for i in details.get_inputs() if i.name != "new_img"}
        self.inputs["traffic_convention"][0, 0] = 1   # drives on the right
        self.inputs["action_t"][0] = STEER_DELAY, 0.5
        self.warps = warps(shift)

    def step(self, frame):
        out = self.run(self.inputs | {"new_img": prepare(frame, self.warps)})
        self.inputs |= {name.removeprefix("next_"): value for name, value in out.items() if name.startswith("next_")}   # its memory goes in again at the next step
        return read(out["outputs"][0], self.where)


class Pace:
    """Picks 20 pictures a second out of the camera's 30."""

    def __init__(self):
        self.due = None

    def wants(self, t):
        if self.due is None or t > self.due + 0.2:   # the first one, or after a gap
            self.due = t
        if t < self.due - 0.5 / 30:
            return False
        self.due += 1 / RATE
        return True


def read(out, where):
    """The parts of the model's output that are used here. A value is followed by the log of its uncertainty."""
    part = {name: out[s] for name, s in where.items()}
    lines, edges = part["lane_lines"][:264].reshape(4, 33, 2), part["road_edges"].reshape(2, 2, 33, 2)
    plan = part["plan"][:33 * 15].reshape(33, 15)
    return {
        "lines": lines, "line_prob": 1 / (1 + np.exp(-part["lane_lines_prob"][1::2])), "edges": edges[0], "edge_std": np.exp(edges[1, :, 0, 0]),
        "path": plan[:, :3], "yaw": plan[:, 11], "yaw_rate": plan[:, 14], "speed": plan[0, 3], "accel": part["action"][0], "motion": part["pose"][:6],
    }


class Openpilot:
    """The model as drive.py uses it. look() returns the same things as Ours in drive.py. Right is positive, and x and rows are for the moved picture, as in track.py."""
    name = "openpilot"

    def __init__(self, loaded, shift, rows):
        self.model, self.pace, self.shift, self.rows = Model(loaded, shift), Pace(), np.array(shift), rows
        self.to_picture = CAMERA @ camera_from_road(shift)
        self.problems = {"left": track.Steady(), "right": track.Steady()}
        self.first = self.last_sure = None
        self.motions = collections.deque(maxlen=60 * RATE)

    def wants(self, t):
        return self.pace.wants(t)

    def pixels(self, points):
        """Columns forward, right, down in meters to x and y in the moved picture."""
        p = self.to_picture @ np.stack([points[:, 1], points[:, 2], points[:, 0]])
        return (p[:2] / p[2]).T - self.shift

    def line_at_rows(self, line):
        points = self.pixels(np.column_stack([X, line])[1:])
        points = points[points[:, 1].argsort()]
        xs = np.interp(self.rows, points[:, 1], points[:, 0], left=-1, right=-1)
        return [-1 if row < track.FIRST_ROW else round(float(x), 1) for x, row in zip(xs, self.rows)]

    def aim_error(self, out, speed):
        """How far the camera points from where it was said to, in pixels to the right and down, from the direction that the car moved in on straight road in the last minute. None until there were 10 seconds of that."""
        if speed > 10 and abs(out["motion"][5]) < 0.02:
            self.motions.append(out["motion"][:3])
        if len(self.motions) < 10 * RATE:
            return None
        return [round(float(v)) for v in self.pixels(np.median(self.motions, axis=0)[None])[0] - (track.CENTER_X, track.HORIZON)]

    def look(self, t, frame, speed):
        out = self.model.step(frame)
        self.first = t if self.first is None else self.first
        sure = dict(zip(("left", "right"), out["line_prob"][1:3]))
        if self.last_sure is None or max(sure.values()) > UNSURE:
            self.last_sure = t
        for side, value in sure.items():
            self.problems[side].update(t, "" if value > UNSURE else "unsure")
        unclear = t - self.last_sure
        reason = "getting ready" if t - self.first < WARM_UP else "unsure of both lines" if unclear > GIVE_UP else ""
        curvature = out["accel"] / max(speed, 2.5) ** 2   # openpilot does the same at low speeds
        most = steer.most_angle(speed)
        middle, ground = out["lines"][1:3].mean(0), np.median(out["lines"][1:3, 3, 1])
        far = (out["path"][:, 0] > 4) & (out["path"][:, 0] < 110)
        edges = [self.pixels(out["path"][far] + (0, side, ground)).round().astype(int).tolist() for side in (-0.9, 0.9)]
        both = " ".join(side for side, value in sure.items() if value > UNSURE)
        return {
            "state": "off" if reason else {"left right": "both", "": "hold"}.get(both, both), "reason": reason, "left_conf": round(float(sure["left"]), 3), "right_conf": round(float(sure["right"]), 3),
            "left": self.line_at_rows(out["lines"][1]), "right": self.line_at_rows(out["lines"][2]), "raw": {"left": [], "right": []}, "path": edges, "lane": None,
            "problems": {side: steady.value for side, steady in self.problems.items()}, "unclear": round(unclear, 2),
            "offset": round(float(-middle[5, 0]), 3), "heading": round(float(np.degrees(np.arctan2(middle[12, 0] - middle[5, 0], X[12] - X[5]))), 2), "curvature": round(float(curvature), 6),
            "steer": None if reason else round(float(np.clip(steer.wheel_angle(curvature, speed), -most, most)), 2), "aim": None, "ahead": track.CENTER_X,
            "aim_error": self.aim_error(out, speed),
        }


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("video", type=Path)
    ap.add_argument("--start", type=float, default=0)
    ap.add_argument("--end", type=float, default=float("inf"))
    ap.add_argument("--shift", type=float, nargs=2, help="where the camera points, in place of DRIVE.aim.json")
    ap.add_argument("--out", type=Path)
    args = ap.parse_args()
    shift = args.shift or json.loads(args.video.with_suffix(".aim.json").read_text())["shift"]
    model, pace = Model(load_for_graphics_card(), shift), Pace()
    video = cv2.VideoCapture(str(args.video))
    video.set(cv2.CAP_PROP_POS_MSEC, args.start * 1000)
    steps, began = [], time.time()
    while video.grab():
        t = video.get(cv2.CAP_PROP_POS_MSEC) / 1000
        if t > args.end:
            break
        if not pace.wants(t):
            continue
        steps.append({"t": t} | model.step(video.retrieve()[1]))
        if len(steps) % 5000 == 0:
            print(f"at {t / 60:.1f} min, {len(steps) / (time.time() - began):.0f} steps/s", flush=True)
    path = args.out or args.video.with_suffix(".comma.npz")
    np.savez(path, shift=shift, X=X, T=T, **{key: np.array([s[key] for s in steps], np.float32 if key != "t" else float) for key in steps[0]})
    print(f"wrote {path}: {len(steps)} steps, {len(steps) / (time.time() - began):.0f} a second")
