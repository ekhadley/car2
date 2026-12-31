"""Find where the camera points, from a recorded drive: python live/calibrate.py data/DRIVE.mkv [--start SECONDS] [--end SECONDS] [--near RIGHT DOWN] [--old]

Needed after the camera was mounted or bumped. One pixel sideways changes the wanted wheel angle by about 0.2 degrees, and drive.py would keep the car off to one side by about 4 cm.
Use a few minutes of straight road with two clear lines, driven normally in the middle of the lane, without lane changes.
The search starts from the first drive's aim and finds nothing when the camera points about 100 pixels away from it. Then give it a rough shift with --near: where the road's far end is in the picture, minus column 710 and row 391.

It looks at pictures spread over that time and measures
    shift    how much further right and down than in the first drive the two lines meet, in pixels
    offset   how far right of the lane's center the camera usually was, in meters. drive.py aims for this place, so it goes where you usually drive
and writes them to camera_aim.json, which drive.py uses for the camera, and to data/DRIVE.aim.json, which it uses when it plays this drive. With --old it writes only the second. For lanes.py, pass the shift with --shift.
It can't notice a camera that is rolled to one side, or a different height. A lane width that is far from the real 3.7 m would be a sign of the second.
"""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np

import lanes
import track

PICTURES = 300
ROUNDS = 3      # the network sees a better picture after each
LEAST = 60      # pictures with two good lines

if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("video", type=Path)
    ap.add_argument("--start", type=float, default=0)
    ap.add_argument("--end", type=float)
    ap.add_argument("--near", type=float, nargs=2, default=(0, 0), metavar=("RIGHT", "DOWN"), help="rough shift to start from, in pixels")
    ap.add_argument("--old", action="store_true", help="the camera was moved since this drive, so leave camera_aim.json alone")
    args = ap.parse_args()
    video = cv2.VideoCapture(str(args.video))
    end = args.end or video.get(cv2.CAP_PROP_FRAME_COUNT) / 30 - 2
    frames = []
    for t in np.linspace(args.start, end, PICTURES):
        video.set(cv2.CAP_PROP_POS_MSEC, t * 1000)
        ok, frame = video.read()
        assert ok, f"no picture at {t:.0f} s"
        frames.append(frame)
    detect = lanes.load_for_laptop()
    rows = np.array([lanes.VIEW[1] + a * lanes.VIEW[3] for a in lanes.ROW_ANCHORS])
    shift = np.array(args.near)
    for _ in range(ROUNDS):
        found = []
        for frame in frames:
            lines = detect(lanes.move(frame, shift.round().tolist()))
            left, right = (track.fit_line(rows, lines[side][0]) for side in ("left", "right"))
            if left is None or right is None:
                continue
            width, down = track.as_pair(left, right)
            if track.WIDTH_RANGE[0] < width < track.WIDTH_RANGE[1] and abs(down) < 60:
                found.append(((left[0] + right[0]) / 2 + (left[1] + right[1]) / 2 * down - track.CENTER_X, down, -(left[1] + right[1]) / 2 * track.HEIGHT, width))
        assert len(found) >= LEAST, f"only {len(found)} of {PICTURES} pictures have two good lines: choose a better stretch with --start and --end"
        found = np.array(found)
        middle, spread = np.median(found, axis=0), np.percentile(found, 75, axis=0) - np.percentile(found, 25, axis=0)
        shift = shift.round() + middle[:2]
        print(f"{len(found)} pictures: lines meet {shift[0]:+.1f} px right and {shift[1]:+.1f} px down of the first drive, half of them within {spread[0]:.0f} and {spread[1]:.0f} px. Camera {middle[2]:+.2f} m right of the lane center, lane {middle[3]:.2f} m wide")
    result = {"shift": [int(v) for v in shift.round()], "offset": round(float(middle[2]), 2), "from": f"{args.video.name}, {args.start:.0f} to {end:.0f} s, {len(found)} pictures"}
    for path in [args.video.with_suffix(".aim.json")] + ([] if args.old else [Path(__file__).parent / "camera_aim.json"]):
        path.write_text(json.dumps(result, indent=4) + "\n")
        print(f"wrote {path}: {result}")
