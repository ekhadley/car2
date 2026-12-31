"""Turn a drive that drive.py recorded into a run for viewer.py: python video/finish.py data/DRIVE.mkv

Needs data/DRIVE.lanes.jsonl and data/DRIVE.control.csv next to it. Writes data/DRIVE.live.json: what the program saw and did at the time, with the real wheel angle, the pushes and the speed.
Also makes data/DRIVE.mp4 for the browser if it isn't there yet, with Tav's graphics card.
In the run, right is positive, as in steer.py. drive.py and the car count left as positive.
"""
import argparse
import csv
import json
import subprocess
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent.parent / "live"))
import lanes
import steer
import track
from drive import ROWS

ap = argparse.ArgumentParser()
ap.add_argument("video", type=Path)
args = ap.parse_args()
pictures = [json.loads(line) for line in args.video.with_suffix(".lanes.jsonl").read_text().splitlines()]
control = list(csv.DictReader(open(args.video.with_suffix(".control.csv"))))
start = float(np.median([p["t"] - (p["number"] - 1) / 30 for p in pictures[:100]]))   # when the video's first picture arrived
clock = np.array([float(row["time"]) for row in control])
nearest = np.searchsorted(clock, [p["t"] + p["delay"] for p in pictures]).clip(0, len(control) - 1)   # the first decision that could use the picture
rows = [control[i] for i in nearest]


def column(name, sign=1):
    return [None if row[name] == "" else round(sign * float(row[name]), 3) for row in rows]


speed = [steer.SPEED if v is None else v for v in column("speed")]
run = {
    "run": "live", "model": pictures[0]["model"], "view": lanes.VIEW, "rows": ROWS.tolist(), "shift": pictures[0]["shift"], "t": [round(p["t"] - start, 3) for p in pictures],
    **{key: [p[key] for p in pictures] for key in ("brightness", "left_conf", "right_conf", "left", "right", "state", "reason", "lane", "offset", "heading", "curvature", "steer", "aim", "ahead", "path")},
    "wheel": column("angle", -1), "push": column("push", -1), "hands": column("hands", -1), "speed": speed, "doing": [row["state"] for row in rows],
    "steering": {"max": steer.MAX_ANGLE, "horizon": track.HORIZON, "focal": track.FOCAL, "height": track.HEIGHT, "distance": [round(steer.look_ahead(v), 1) for v in speed], "degrees_per_curvature": [round(float(steer.wheel_angle(1, v))) for v in speed]},
}
path = args.video.with_suffix(".live.json")
path.write_text(json.dumps(run, separators=(",", ":")))
print(f"wrote {path}: {len(pictures)} pictures, steering in {100 * run['doing'].count('steering') / len(pictures):.0f}% of them")
if not args.video.with_suffix(".mp4").exists():
    subprocess.run(["ffmpeg", "-hide_banner", "-loglevel", "error", "-stats", "-i", args.video, "-c:v", "h264_nvenc", "-preset", "p4", "-cq", "28", "-g", "15", "-pix_fmt", "yuv420p", "-movflags", "+faststart", args.video.with_suffix(".mp4")], check=True)
