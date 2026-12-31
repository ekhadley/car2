"""Run Ultra-Fast-Lane-Detection v2 (TuSimple weights) on a drive and save the detections for the viewer.

python live/lanes.py data/DRIVE.mkv                             writes data/DRIVE.res18.json
python live/lanes.py data/DRIVE.mkv --model res34 --run mytest  writes data/DRIVE.mytest.json

After the camera was mounted again, pass --shift with the numbers from calibrate.py. All x and rows are for the moved picture.

Only the two lines of the car's own lane are kept. The json holds one entry per video frame:
    t            seconds from the start of the video
    brightness   mean pixel value, 0-255
    left_conf    the network's mean probability that the line exists, 0-1 (also right_conf)
    left         x of the line in frame pixels at each image row in "rows", -1 where it was not found (also right)
"""
import argparse
import json
import time
from pathlib import Path

import cv2
import numpy as np
import onnxruntime as ort
import openvino

MEAN = np.array([0.485, 0.456, 0.406], np.float32)
STD = np.array([0.229, 0.224, 0.225], np.float32)
CROP_RATIO = 0.8  # the network sees the bottom 80% of its view
ROW_ANCHORS = np.linspace(160, 710, 56) / 720
# Part of the 1280x720 frame shown to the network (x, y, w, h). It puts the horizon and the lane where they are in
# the network's training videos. With the full frame, the left line is badly wrong. Redo this if the camera is re-aimed.
VIEW = (170, 122, 1063, 598)
LANES = {"left": 1, "right": 2}


def load_model(name):
    session = ort.InferenceSession(f"models/ufldv2_tusimple_{name}_320x800.onnx", providers=["CUDAExecutionProvider", "CPUExecutionProvider"])
    print("running on", session.get_providers()[0])
    return session


def prepare(frame, net_h, net_w):
    """The network's input for a frame."""
    x0, y0, w, h = VIEW
    img = cv2.resize(frame[y0:y0 + h, x0:x0 + w], (net_w, int(net_h / CROP_RATIO)))[-net_h:]
    img = (cv2.cvtColor(img, cv2.COLOR_BGR2RGB).astype(np.float32) / 255 - MEAN) / STD
    return img.transpose(2, 0, 1)[None]


def read_lines(loc, exist):
    """Turn the network's two outputs into {"left": (xs, confidence), "right": ...}; xs has one x in frame pixels per row anchor, nan where not found."""
    x0, _, w, _ = VIEW
    loc, exist = loc[0], exist[0]
    grid = loc.shape[0]
    exist_prob = 1 / (1 + np.exp(exist[0] - exist[1]))
    result = {}
    for side, lane in LANES.items():
        xs = np.full(len(ROW_ANCHORS), np.nan)
        for k in np.flatnonzero(exist_prob[:, lane] > 0.5):
            best = loc[:, k, lane].argmax()
            cells = np.arange(max(0, best - 1), min(grid - 1, best + 1) + 1)
            weights = np.exp(loc[cells, k, lane] - loc[best, k, lane])
            xs[k] = x0 + ((weights * cells).sum() / weights.sum() + 0.5) / (grid - 1) * w
        if np.isfinite(xs).sum() < len(xs) / 4:
            xs[:] = np.nan
        result[side] = (xs, float(exist_prob[:, lane].mean()))
    return result


def detect(session, frame):
    net_in = session.get_inputs()[0]
    return read_lines(*session.run(["loc_row", "exist_row"], {net_in.name: prepare(frame, *net_in.shape[2:])}))


def load_for_laptop():
    """The res18 network on the processor, for Gale, which has no NVIDIA card. It gives the same lines as the others. Returns a function that does what detect() does."""
    core = openvino.Core()
    model = core.read_model("models/ufldv2_tusimple_res18_320x800.onnx")
    model = openvino.Model([model.output("loc_row"), model.output("exist_row")], model.get_parameters(), "lanes")   # leaves out what isn't needed
    network = core.compile_model(model, "CPU", {"PERFORMANCE_HINT": "LATENCY"})
    size = model.input(0).shape[2:]
    return lambda frame: read_lines(*network(prepare(frame, *size)).to_tuple())


def move(frame, shift):
    """Move the picture so that the horizon and the road's far end are where VIEW and track.py expect them. shift is how far right and down the camera sees them."""
    return cv2.warpAffine(frame, np.float32([[1, 0, -shift[0]], [0, 1, -shift[1]]]), (frame.shape[1], frame.shape[0])) if any(shift) else frame


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("video", type=Path)
    ap.add_argument("--model", default="res18", choices=["res18", "res34"])
    ap.add_argument("--run", help="name of this run in the viewer (default: the model name)")
    ap.add_argument("--shift", type=int, nargs=2, default=(0, 0), metavar=("RIGHT", "DOWN"), help="how far the camera's aim differs from the first drive, in pixels, from calibrate.py")
    ap.add_argument("--end", type=float, default=float("inf"), help="stop after this many seconds")
    args = ap.parse_args()
    run = args.run or args.model

    session = load_model(args.model)
    video = cv2.VideoCapture(str(args.video))
    out = {"run": run, "model": args.model, "view": VIEW, "shift": args.shift, "rows": [round(VIEW[1] + a * VIEW[3]) for a in ROW_ANCHORS[::2]]}
    out |= {key: [] for key in ("t", "brightness", "left_conf", "right_conf", "left", "right")}
    began = time.time()
    while True:
        ok, frame = video.read()
        t = video.get(cv2.CAP_PROP_POS_MSEC) / 1000
        if not ok or t > args.end:
            break
        lanes = detect(session, move(frame, args.shift))
        out["t"].append(round(t, 3))
        out["brightness"].append(round(float(frame[::8, ::8].mean()), 1))
        for side, (xs, confidence) in lanes.items():
            out[f"{side}_conf"].append(round(confidence, 3))
            out[side].append([-1 if np.isnan(x) else round(x) for x in xs[::2]])
        n = len(out["t"])
        if n % 1000 == 0:
            print(f"{n} frames, at {t / 60:.1f} min, {n / (time.time() - began):.0f} frames/s", flush=True)
    path = args.video.with_suffix(f".{run}.json")
    path.write_text(json.dumps(out, separators=(",", ":")))
    print(f"wrote {path}")
