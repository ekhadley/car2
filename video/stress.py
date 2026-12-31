"""Score the detector and the cleanup on damaged versions of the labeled frames: python video/stress.py [--split tune]

Each labeled frame is replayed with the 1.5 seconds before it, all damaged the same way, so the tracker runs as it would live.
Where the damage moves the picture, the labels are moved with it. Verdicts are the ones from evals.py.
"""
import argparse
import json
import subprocess
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).parent.parent / "live"))
from evals import judge
from lanes import ROW_ANCHORS, VIEW, detect, load_model
from track import track

SECONDS = 1.5
ROWS = [round(VIEW[1] + a * VIEW[3]) for a in ROW_ANCHORS[::2]]
Y, X = np.mgrid[0:720, 0:1280].astype(np.float32)
GLARE = np.exp(-((X - 760) ** 2 + (Y - 330) ** 2) / (2 * 170 ** 2))[..., None] * 300 + 40


def shift(dx, dy):
    return lambda im: cv2.warpAffine(im, np.float32([[1, 0, dx], [0, 1, dy]]), (1280, 720), borderMode=cv2.BORDER_REPLICATE)


DAMAGE = {  # name: (function, how far it moves the picture in x and y)
    "undamaged": (lambda im: im, (0, 0)),
    "very dark": (lambda im: (im * 0.25).astype(np.uint8), (0, 0)),
    "overexposed": (lambda im: np.clip(im * 1.9 + 30, 0, 255).astype(np.uint8), (0, 0)),
    "out of focus": (lambda im: cv2.GaussianBlur(im, (0, 0), 6), (0, 0)),
    "grainy": (lambda im: np.clip(im + np.random.default_rng(int(im[0, 0, 0])).normal(0, 35, im.shape), 0, 255).astype(np.uint8), (0, 0)),
    "low sun glare": (lambda im: np.clip(im + GLARE, 0, 255).astype(np.uint8), (0, 0)),
    "camera tilted 2 deg": (shift(0, 32), (0, 32)),
    "camera turned 3 deg": (shift(48, 0), (48, 0)),
}


def clips(split):
    """[(frame info, label, [(t, jpeg bytes), ...])] for the labeled frames of a split, without the repeats."""
    labels = {label["id"]: label for label in map(json.loads, Path("data/labels/labels.jsonl").read_text().splitlines())}
    frames = [f for f in json.loads(Path("data/labels/frames.json").read_text()) if f["id"] in labels and f["split"] == split and f["group"] != "repeat"]
    out = []
    for drive in {f["drive"] for f in frames}:
        probe = subprocess.run(["ffprobe", "-v", "error", "-select_streams", "v", "-show_entries", "packet=pts_time,size,pos", "-of", "csv=p=0", f"data/{drive}.mkv"], capture_output=True, text=True, check=True).stdout
        packets = [line.split(",")[:3] for line in probe.split()]
        t = np.array([float(p[0]) for p in packets]) - float(packets[0][0])
        with open(f"data/{drive}.mkv", "rb") as video:
            for f in (f for f in frames if f["drive"] == drive):
                last, clip = int(np.abs(t - f["t"]).argmin()), []
                for i in np.flatnonzero((t >= t[last] - SECONDS) & (t <= t[last])):
                    video.seek(int(packets[i][2]))
                    data = video.read(int(packets[i][1]) + 64)
                    clip.append((t[i], data[data.index(b"\xff\xd8\xff"):]))
                out.append((f, labels[f["id"]], clip))
    return out


def score(name, split):
    damage, (dx, dy) = DAMAGE[name]
    session, results = load_model("res18"), []
    for f, label, clip in clips(split):
        moved = {s: {"state": label[s]["state"], "points": [[x + dx, y + dy] for x, y in label[s]["points"]]} for s in ("left", "right")}
        run = {"rows": ROWS, "t": [], "left": [], "right": []} | {k: None for k in ("model", "view", "brightness", "left_conf", "right_conf")}
        for t, jpeg in clip:
            lanes = detect(session, damage(cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)))
            run["t"].append(float(t))
            for s in ("left", "right"):
                run[s].append([-1 if np.isnan(x) else round(x) for x in lanes[s][0][::2]])
        clean = track(run)
        results.append((f["group"], judge(run, -1, moved)[0], judge(clean, -1, moved)[0], clean["reason"][-1]))
    return name, results


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--split", choices=["tune", "test"], default="tune")
    args = ap.parse_args()
    with ProcessPoolExecutor(4) as pool:
        for name, results in pool.map(score, DAMAGE, [args.split] * len(DAMAGE)):
            for group in ("random", "hard"):
                rows = [r for r in results if r[0] == group]
                text = "   ".join(f"{who}: right {sum(r[k] == 'right' for r in rows):2d} WRONG {sum(r[k] == 'WRONG' for r in rows):2d} off {sum(r[k] == 'off' for r in rows):2d}" for who, k in (("raw", 1), ("clean", 2)))
                print(f"{name:20s} {group:6s} n={len(rows)}   {text}", flush=True)
