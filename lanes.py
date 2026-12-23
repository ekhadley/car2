"""Run Ultra-Fast-Lane-Detection v2 (TuSimple weights) on a drive and save the detections for the viewer.

python lanes.py data/DRIVE.mkv                             writes data/DRIVE.res18.json
python lanes.py data/DRIVE.mkv --model res34 --run mytest  writes data/DRIVE.mytest.json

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


def detect(session, frame):
    """Return {"left": (xs, confidence), "right": ...}; xs has one x in frame pixels per row anchor, nan where not found."""
    x0, y0, w, h = VIEW
    net_in = session.get_inputs()[0]
    net_h, net_w = net_in.shape[2], net_in.shape[3]
    img = cv2.resize(frame[y0:y0 + h, x0:x0 + w], (net_w, int(net_h / CROP_RATIO)))[-net_h:]
    img = (cv2.cvtColor(img, cv2.COLOR_BGR2RGB).astype(np.float32) / 255 - MEAN) / STD
    loc, exist = session.run(["loc_row", "exist_row"], {net_in.name: img.transpose(2, 0, 1)[None]})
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


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("video", type=Path)
    ap.add_argument("--model", default="res18", choices=["res18", "res34"])
    ap.add_argument("--run", help="name of this run in the viewer (default: the model name)")
    ap.add_argument("--end", type=float, default=float("inf"), help="stop after this many seconds")
    args = ap.parse_args()
    run = args.run or args.model

    session = load_model(args.model)
    video = cv2.VideoCapture(str(args.video))
    out = {"run": run, "model": args.model, "view": VIEW, "rows": [round(VIEW[1] + a * VIEW[3]) for a in ROW_ANCHORS[::2]]}
    out |= {key: [] for key in ("t", "brightness", "left_conf", "right_conf", "left", "right")}
    began = time.time()
    while True:
        ok, frame = video.read()
        t = video.get(cv2.CAP_PROP_POS_MSEC) / 1000
        if not ok or t > args.end:
            break
        lanes = detect(session, frame)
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
