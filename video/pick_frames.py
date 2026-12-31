"""Pick the frames to label by hand and save them to data/labels/. Run once: a rerun would change the set.

random    spread evenly over the marked highway, for an honest average
hard      where the two models disagree or their lines look wrong, plus a stretch of road with no lines
repeat    copies of random frames, to measure how consistent the labels themselves are

The highway is cut into 40-second blocks that alternate between "tune" and "test". Thresholds are chosen on tune only.
"""
import json
import subprocess
from pathlib import Path

import cv2
import numpy as np

DRIVE = "drive_2026-12-22_09-54-51"
GOOD_LIGHT = [(212, 645)]
DARK = [(915, 1125), (1255, 1630)]
NO_LINES = [(840, 905)]
OUT = Path("data/labels")
rng = np.random.default_rng(0)

runs = [json.load(open(f"data/{DRIVE}.{name}.json")) for name in ("res18", "res34")]
t = np.array(runs[0]["t"])
xs = np.array([[r["left"], r["right"]] for r in runs], float)  # run, side, frame, row
xs[xs < 0] = np.nan


def inside(spans):
    return np.any([(t >= a) & (t < b) for a, b in spans], axis=0)


def even(spans, n):
    """n frames, one at a random moment in each of n equal slices of the spans."""
    frames = np.flatnonzero(inside(spans))
    return [int(rng.choice(part)) for part in np.array_split(frames, n)]


def hardest(spans, n, score, taken, gap=1.2):
    """The n highest-scoring frames that are at least gap seconds from each other and from the taken ones."""
    picked = []
    for i in np.argsort(-np.where(inside(spans), score, -1)):
        if len(picked) == n:
            return picked
        if all(abs(t[i] - t[j]) >= gap for j in taken + picked):
            picked.append(int(i))
    raise ValueError("not enough frames")


near = slice(8, None)  # rows below the horizon
width = xs[0, 1, :, 22] - xs[0, 0, :, 22]
odd_width = np.nan_to_num(np.abs(width / np.nanmedian(width) - 1), nan=1)
with np.errstate(all="ignore"):
    disagree = np.nan_to_num(np.nanmax(np.nanmean(np.abs(xs[0] - xs[1])[:, :, near], axis=2), axis=0), nan=200) / 100
    ragged = np.nan_to_num(np.nanmax(np.nanmean(np.abs(np.diff(xs[0][:, :, near], n=2, axis=2)), axis=2), axis=0), nan=50) / 25
score = np.clip(odd_width, 0, 1) + np.clip(disagree, 0, 1) + np.clip(ragged, 0, 1)

random = even(GOOD_LIGHT, 60) + even(DARK, 40)
hard = hardest(GOOD_LIGHT, 45, score, random) + hardest(DARK, 45, score, random) + even(NO_LINES, 10)
repeat = [int(i) for i in rng.choice(random, 15, replace=False)]
frames = [{"i": i, "group": g} for g, group in (("random", random), ("hard", hard), ("repeat", repeat)) for i in group]
order = np.concatenate([rng.permutation(200), 200 + rng.permutation(15)])
order = np.concatenate([order[:100], np.array([x for pair in zip(order[100:], np.append(order[200:], [-1] * 100)) for x in pair if x >= 0])])[:215]
order = list(dict.fromkeys(int(x) for x in order))
assert sorted(order) == list(range(215))

OUT.mkdir(exist_ok=False)
# Every video frame is a whole JPEG, so frame number i is read straight from its position in the file. Seeking by time is not exact.
probe = subprocess.run(["ffprobe", "-v", "error", "-select_streams", "v", "-show_entries", "packet=pos,size", "-of", "csv=p=0", f"data/{DRIVE}.mkv"], capture_output=True, text=True, check=True).stdout
packets = [[int(x) for x in line.split(",")[:2]] for line in probe.split()]
assert len(packets) == len(t), (len(packets), len(t))
raw = open(f"data/{DRIVE}.mkv", "rb")
listing = []
for number, f in enumerate(frames[j] for j in order):
    i = f["i"]
    size, pos = packets[i]
    raw.seek(pos)
    data = raw.read(size + 64)
    data = data[data.index(b"\xff\xd8\xff"):][:size]
    image = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
    brighter = image[::8, ::8].mean() - runs[0]["brightness"][i]  # imdecode is always 0.5-0.7 brighter than the video reader
    assert 0.3 < brighter < 0.9, (i, brighter)
    name = f"{number:03d}.jpg"
    (OUT / name).write_bytes(data)
    listing.append({"id": number, "image": name, "drive": DRIVE, "t": float(t[i]), "group": f["group"], "light": "dark" if t[i] > 650 else "good", "split": "test" if int(t[i] // 40) % 2 else "tune", "brightness": runs[0]["brightness"][i]})
(OUT / "frames.json").write_text(json.dumps(listing, indent=1))
for key in ("group", "light", "split"):
    print(key, {v: sum(f[key] == v for f in listing) for v in sorted({f[key] for f in listing})})
