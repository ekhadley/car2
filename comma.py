"""Run openpilot's driving model on a recorded drive and save what it sees and what it would do.

python comma.py data/DRIVE.mkv                      writes data/DRIVE.comma.npz
python comma.py data/DRIVE.mkv --start 400 --end 500 --out /tmp/x.npz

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
import io
import json
import pickle
import time
from pathlib import Path

import cv2
import numpy as np
import onnxruntime as ort

import track

MODEL = "models/openpilot_1.0_small.onnx"
RATE = 20
X = 192 * (np.arange(33) / 32) ** 2
T = 10 * (np.arange(33) / 32) ** 2
SIZE = (512, 256)
VIEWS = {"narrow": (910, 47.6), "wide": (455, 151.8)}   # focal length and horizon row of the two pictures that the model takes
CAMERA = np.array([[track.FOCAL, 0, 640], [0, track.FOCAL, 360], [0, 0, 1.0]])
STEER_DELAY = 0.2 + 0.075   # seconds from picture to effect. Guess for the car, plus what openpilot adds for the model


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


def empty_inputs(shapes):
    """Everything but the picture, for the first step. The model's memory of the last seconds goes in and comes out again at each step."""
    inputs = {name: np.zeros(shape, np.uint8 if name == "state_img_q" else np.float32) for name, shape in shapes.items() if name != "new_img"}
    inputs["traffic_convention"][0, 0] = 1   # drives on the right
    inputs["action_t"][0] = STEER_DELAY, 0.5
    return inputs


def read(out, where):
    """The parts of the model's output that are used here. A value is followed by the log of its uncertainty."""
    part = {name: out[s] for name, s in where.items()}
    lines, edges = part["lane_lines"][:264].reshape(4, 33, 2), part["road_edges"].reshape(2, 2, 33, 2)
    plan = part["plan"][:33 * 15].reshape(33, 15)
    return {
        "lines": lines, "line_prob": 1 / (1 + np.exp(-part["lane_lines_prob"][1::2])), "edges": edges[0], "edge_std": np.exp(edges[1, :, 0, 0]),
        "path": plan[:, :3], "yaw": plan[:, 11], "yaw_rate": plan[:, 14], "speed": plan[0, 3], "accel": part["action"][0], "motion": part["pose"][:6],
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
    session = ort.InferenceSession(MODEL, providers=["CUDAExecutionProvider", "CPUExecutionProvider"])
    print("running on", session.get_providers()[0])
    where = output_slices(session.get_modelmeta().custom_metadata_map)
    inputs, matrices = empty_inputs({i.name: i.shape for i in session.get_inputs()}), warps(shift)
    names = [o.name for o in session.get_outputs()]

    video = cv2.VideoCapture(str(args.video))
    video.set(cv2.CAP_PROP_POS_MSEC, args.start * 1000)
    steps, due, began = [], None, time.time()
    while video.grab():
        t = video.get(cv2.CAP_PROP_POS_MSEC) / 1000
        if t > args.end:
            break
        due = t if due is None else due
        if t < due - 0.5 / 30:   # the video has 30 pictures a second: take the one nearest to each step
            continue
        due += 1 / RATE
        out = dict(zip(names, session.run(names, inputs | {"new_img": prepare(video.retrieve()[1], matrices)})))
        inputs |= {name.removeprefix("next_"): value for name, value in out.items() if name.startswith("next_")}
        steps.append({"t": t} | read(out["outputs"][0], where))
        if len(steps) % 5000 == 0:
            print(f"at {t / 60:.1f} min, {len(steps) / (time.time() - began):.0f} steps/s", flush=True)
    path = args.out or args.video.with_suffix(".comma.npz")
    np.savez(path, shift=shift, X=X, T=T, **{key: np.array([s[key] for s in steps], np.float32 if key != "t" else float) for key in steps[0]})
    print(f"wrote {path}: {len(steps)} steps, {len(steps) / (time.time() - began):.0f} a second")
