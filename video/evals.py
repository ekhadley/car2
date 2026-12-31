"""Score runs against the hand labels: python video/evals.py data/DRIVE.res18.json data/DRIVE.res18-clean.json [--split test]

For each labeled frame, a run is
    right     it gave a lane, and the lane center is within LIMIT meters of the label at both the near and the far row
    WRONG     it gave a lane that is further off than that, or gave one where the label says there is none
    off       it gave no lane, so the system would not steer
WRONG is the number that has to be close to zero. Off is safe, but makes the system less useful.
Choose thresholds on the tune split only, and look at the test split rarely.
"""
import argparse
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent.parent / "live"))
from track import FAR, NEAR, meters_per_pixel

LIMIT = 0.3  # meters
ROWS = (NEAR, FAR)
SIDES = ("left", "right")


def label_x(line, row):
    """x of a labeled line at an image row, nan if the row is outside the labeled part."""
    points = np.array(sorted(line["points"], key=lambda p: p[1])).reshape(-1, 2)
    return np.interp(row, points[:, 1], points[:, 0], left=np.nan, right=np.nan) if len(points) else np.nan


def run_x(run, side, i, row):
    xs, rows = np.array(run[side][i], float), np.array(run["rows"], float)
    found = xs >= 0
    return np.interp(row, rows[found], xs[found], left=np.nan, right=np.nan) if found.any() else np.nan


def judge(run, i, label):
    """Returns (verdict, line errors in meters at the near row for clearly visible lines)."""
    given = {(s, row): run_x(run, s, i, row) for s in SIDES for row in ROWS}
    if any(np.isnan(x) for x in given.values()):
        return "off", []
    truth = {(s, row): label_x(label[s], row) for s in SIDES for row in ROWS}
    error = {key: (given[key] - truth[key]) * meters_per_pixel(key[1]) for key in given}
    visible = [abs(error[s, NEAR]) for s in SIDES if label[s]["state"] == "clear" and np.isfinite(error[s, NEAR])]
    if all(label[s]["state"] == "none" for s in SIDES):
        return "WRONG", visible
    center = [np.nanmean([error[s, row] for s in SIDES]) for row in ROWS if any(np.isfinite(error[s, row]) for s in SIDES)]
    if not center:
        return "unscored", visible
    return "right" if max(np.abs(center)) <= LIMIT else "WRONG", visible


def interval(k, n):
    """95% Wilson interval for k out of n."""
    p, z = k / n, 1.96
    middle, half = p + z * z / (2 * n), z * np.sqrt(p * (1 - p) / n + z * z / (4 * n * n))
    return max(0, middle - half) / (1 + z * z / n), (middle + half) / (1 + z * z / n)


def consistency(frames, labels):
    """How far apart two labels of the same picture are, in meters at the near row."""
    apart = []
    for f in frames:
        if f["group"] == "repeat" and f["id"] in labels:
            first = next(g for g in frames if g["group"] == "random" and g["t"] == f["t"])
            if first["id"] in labels:
                apart += [abs(label_x(labels[f["id"]][s], NEAR) - label_x(labels[first["id"]][s], NEAR)) * meters_per_pixel(NEAR) for s in SIDES]
    return np.array([a for a in apart if np.isfinite(a)])


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", type=Path, nargs="+")
    ap.add_argument("--split", choices=["tune", "test"], default="tune")
    ap.add_argument("--labels", type=Path, default=Path("data/labels/labels.jsonl"))
    ap.add_argument("--list", action="store_true", help="print the time of every WRONG frame")
    args = ap.parse_args()

    frames = json.loads(Path("data/labels/frames.json").read_text())
    labels = {label["id"]: label for label in map(json.loads, args.labels.read_text().splitlines())}
    print(f"{len(labels)} of {len(frames)} frames labeled, scoring the {args.split} split")
    apart = consistency(frames, labels)
    if len(apart):
        print(f"same line labeled twice: {np.median(apart) * 100:.0f} cm apart (median), {apart.max() * 100:.0f} cm at worst, {len(apart)} lines")
    for path in args.runs:
        run = json.loads(path.read_text())
        t = np.array(run["t"])
        print(f"\n{run['run']}")
        for group, light in (("random", "good"), ("random", "dark"), ("hard", "good"), ("hard", "dark")):
            chosen = [f for f in frames if f["id"] in labels and (f["group"], f["light"], f["split"]) == (group, light, args.split)]
            results = [(f, *judge(run, int(np.abs(t - f["t"]).argmin()), labels[f["id"]])) for f in chosen]
            n = sum(verdict != "unscored" for _, verdict, _ in results)
            if not n:
                continue
            count = {v: sum(verdict == v for _, verdict, _ in results) for v in ("right", "WRONG", "off", "unscored")}
            errors = [e for _, _, es in results for e in es]
            low, high = interval(count["WRONG"], n)
            line = f"  {group:6s} {light:4s} n={n:3d}  right {count['right'] / n:4.0%}  WRONG {count['WRONG'] / n:4.0%} ({low:.0%}-{high:.0%})  off {count['off'] / n:4.0%}"
            print(line + (f"  line error {np.median(errors) * 100:.0f} cm median, {np.percentile(errors, 95) * 100:.0f} cm p95" if errors else "") + (f"  unscored {count['unscored']}" if count["unscored"] else ""))
            if args.list:
                print("".join(f"      {int(f['t'] // 60)}:{f['t'] % 60:05.2f} picture {f['id'] + 1}\n" for f, verdict, _ in results if verdict == "WRONG"), end="")
