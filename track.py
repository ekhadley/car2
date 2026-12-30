"""Turn the network's raw lane points into a lane we trust, or into "off".

python track.py data/DRIVE.res18.json     writes data/DRIVE.res18-clean.json, which the viewer shows as another run

It goes through the frames in order and only uses the past, so the same Tracker can run live. Every frame ends in one state:
    both    both lines passed every check
    left    only the left line passed; the right one is placed one lane width away (also "right")
    hold    neither line passed, so the last lane is kept for up to MAX_GAP
    off     nothing can be trusted: do not steer

Geometry: on a flat road a point at image row y is HEIGHT * FOCAL / (y - HORIZON) meters away, and one pixel there is
HEIGHT / (y - HORIZON) meters wide. A lane line is x = a + b * (y - HORIZON) + c / (y - HORIZON), where b is its distance
to the side of the camera in units of HEIGHT, a is the direction of the road, and c is its curvature.
"""
import argparse
import collections
import json
from pathlib import Path

import numpy as np

HORIZON = 391          # image row where the two lines meet, median over the first drive
CENTER_X = 710         # image column where they meet when the car points along the road, same source
LANE_WIDTH = 3.66      # meters (12 feet), assumed
HEIGHT = 1.52          # camera height in meters: what makes the usual lane come out LANE_WIDTH wide. Replace with a tape measurement
FOCAL = 907            # pixels, for a 70 degree wide view, a guess. Only affects heading and curvature

FIRST_ROW = 425        # rows closer to the horizon than this are too small to measure
NEAR, FAR = 620, 500   # rows where lines are compared between frames
MIN_FOUND = 0.7        # share of rows where the network must have found the line
BEST_POINTS = 0.8      # share of the points that must lie on a smooth line; the rest are ignored as strays
MAX_RESIDUAL = 5       # pixels: typical distance of those points from the line
WIDTH_RANGE = (2.9, 4.3)     # meters
WIDTH_STEP = 0.12      # a lane may differ by this share from the recent width
MAX_HORIZON_ERROR = 14 # pixels: where the two lines meet, compared to HORIZON. This is the check that they are parallel
JUMP = 0.15            # meters a line may move from one frame to the next
JUMP_SPEED = 0.6       # plus this many meters per second since the line was last trusted
MAX_ONE_LINE = 4.0     # seconds on one line before switching off. With one line hidden for 10 s, the lane was still within 0.16 m 95% of the time. Exits and side roads are the risk
MAX_DISAGREE = 2.0     # the same, but counting only the time in which both lines were clear and did not fit together. At a side road one of them leads away, and it is not known which
MAX_GAP = 1.0          # seconds without a trusted frame before switching off. In 1 s the lane moved less than 0.23 m 95% of the time
REACQUIRE = 0.5        # seconds both lines must be good before switching on
SHOW_BAD = 0.5         # a line is shown as bad when it mostly was during this many seconds
SHOW_GOOD = 1.5        # and as good again when it nearly always was during this many. Together they show 4 to 16 changes a minute instead of 100 to 340
MAX_OFFSET = 1.2       # meters from the lane center: more than this is a lane change or a turn
SMOOTH = 0.4           # weight of the newest frame


def meters_per_pixel(row):
    return HEIGHT / (row - HORIZON)


def x_of(line, rows):
    d = np.asarray(rows, float) - HORIZON
    return line[0] + line[1] * d + line[2] / d


def fit_line(rows, xs):
    """Fit one line to the points, ignoring outliers. Returns (a, b, c), or None if the points do not form a line."""
    use = rows >= FIRST_ROW
    use &= np.isfinite(xs)
    if not enough(rows, xs):
        return None
    d, x = rows[use] - HORIZON, xs[use]
    basis = np.stack([np.ones(len(d)), d, 1 / d], axis=1)
    straight = np.array([[0, 0, 4 / 1500]])  # pulls the curvature toward zero, since these roads are nearly straight
    weight = np.ones(len(d))
    for _ in range(6):
        line = np.linalg.lstsq(np.vstack([basis * weight[:, None], straight]), np.append(x * weight, 0), rcond=None)[0]
        error = np.abs(basis @ line - x)
        weight = np.sqrt(1 / np.maximum(1, error / 3))
    best = np.sort(error)[:int(np.ceil(BEST_POINTS * len(error)))]
    return line if np.sqrt((best ** 2).mean()) < MAX_RESIDUAL else None


def enough(rows, xs):
    """Whether the network found the line in enough rows to judge it."""
    return np.isfinite(xs[rows >= FIRST_ROW]).sum() >= MIN_FOUND * (rows >= FIRST_ROW).sum()


def off_center(lane):
    """Meters right of the lane center."""
    return -(lane[0][1] + lane[1][1]) / 2 * HEIGHT


def as_pair(left, right):
    """Width in meters and the row error of the point where the lines meet."""
    slope = right[1] - left[1]
    return slope * HEIGHT, (left[0] - right[0]) / slope if slope > 0 else np.inf


def moved(line, before):
    """Meters the line moved sideways, at the worse of the two rows."""
    return max(abs(x_of(line, row) - x_of(before, row)) * meters_per_pixel(row) for row in (NEAR, FAR))


class Steady:
    """What is wrong with a line, "" for nothing, for showing it. Single bad frames don't change it."""

    def __init__(self):
        self.recent, self.value = collections.deque(), "missing"

    def update(self, t, problem):
        self.recent.append((t, problem))
        while t - self.recent[0][0] > SHOW_GOOD:
            self.recent.popleft()
        long = [p for _, p in self.recent]
        short = [p for seen, p in self.recent if t - seen <= SHOW_BAD]
        if sum(map(bool, short)) > 0.6 * len(short) and self.value not in filter(None, long):   # it keeps the same word while that still happens
            self.value = collections.Counter(filter(None, short)).most_common(1)[0][0]
        elif sum(map(bool, long)) <= 0.1 * len(long):
            self.value = ""


class Tracker:
    def __init__(self):
        self.lane = None          # smoothed (left, right) while on
        self.width = LANE_WIDTH   # recent lane width
        self.problems = {"left": Steady(), "right": Steady()}   # what is wrong with each line, "" for nothing
        self.last_good = self.last_both = self.good_since = self.candidate = self.before = None
        self.disagreed = 0.0

    def switch_off(self, why):
        self.lane = self.good_since = self.candidate = None
        return "off", why

    def update(self, t, rows, left_xs, right_xs):
        """Returns (state, reason). The trusted lines are in self.lane, or None when off."""
        self.dt, self.before = 0.0 if self.before is None else min(t - self.before, 0.2), t
        lines = {"left": fit_line(rows, left_xs), "right": fit_line(rows, right_xs)}
        problems = {side: "" if line is not None else "ragged" if enough(rows, xs) else "missing" for (side, line), xs in zip(lines.items(), (left_xs, right_xs))}
        state, reason = self.decide(t, lines, problems)
        for side, problem in problems.items():
            self.problems[side].update(t, problem)
        return state, reason

    def decide(self, t, lines, problems):
        left, right = lines["left"], lines["right"]
        pair_problem = "line missing or ragged"
        if left is not None and right is not None:
            width, horizon_error = as_pair(left, right)
            if not WIDTH_RANGE[0] < width < WIDTH_RANGE[1] or abs(width / self.width - 1) > WIDTH_STEP:
                pair_problem = "lane width"
            elif abs(horizon_error) > MAX_HORIZON_ERROR:
                pair_problem = "lines not parallel"
            else:
                pair_problem = "" if abs(off_center((left, right))) < MAX_OFFSET else "far from lane center"

        if self.lane is None:
            if pair_problem:
                self.good_since = self.candidate = None
                if left is not None and right is not None:
                    problems["left"] = problems["right"] = "doesn't fit"
                self.width += 0.02 * (LANE_WIDTH - self.width)
                return "off", pair_problem
            if self.candidate and max(moved(left, self.candidate[0]), moved(right, self.candidate[1])) > JUMP:
                self.good_since = None
            self.candidate = (left, right)
            self.good_since = t if self.good_since is None else self.good_since
            if t - self.good_since < REACQUIRE:
                return "off", "waiting for steady lines"
            self.lane, self.last_good, self.last_both, self.disagreed = (left, right), t, t, 0.0
            return "both", ""

        allowed = JUMP + JUMP_SPEED * (t - self.last_good)
        left_ok = left is not None and moved(left, self.lane[0]) < allowed
        right_ok = right is not None and moved(right, self.lane[1]) < allowed
        if not pair_problem and left_ok and right_ok:
            state, new = "both", (left, right)
            self.width += 0.02 * (width - self.width)
            self.last_both, self.disagreed = t, 0.0
        elif left_ok or right_ok:
            if left_ok and right_ok:  # the pair is implausible but neither line jumped: keep the one that moved less
                left_ok = moved(left, self.lane[0]) <= moved(right, self.lane[1])
                right_ok = not left_ok
            shift = np.array([0, self.width / HEIGHT, 0])
            state, new = ("left", (left, left + shift)) if left_ok else ("right", (right - shift, right))
        else:
            state, new = "hold", self.lane
        if state != "both":
            for side, ok in (("left", left_ok), ("right", right_ok)):
                if not ok:
                    problems[side] = problems[side] or ("doesn't fit" if left is not None and right is not None and pair_problem else "jumped")
            if left is not None and right is not None:
                self.disagreed += self.dt
            if self.disagreed > MAX_DISAGREE:
                return self.switch_off("the lines disagree")
            if t - self.last_both > MAX_ONE_LINE:
                return self.switch_off("one line for too long")
            if state == "hold" and t - self.last_good > MAX_GAP:
                return self.switch_off(pair_problem or "line jumped")
        if state != "hold":
            self.lane = tuple(old + SMOOTH * (now - old) for old, now in zip(self.lane, new))
            self.last_good = t
        if abs(off_center(self.lane)) > MAX_OFFSET:
            return self.switch_off("far from lane center")
        return state, pair_problem or ("" if state == "both" else "line jumped")


def describe(lane, rows):
    """The numbers that are saved for a frame, from a pair of lines (Tracker.lane), or from None."""
    if lane is None:
        return {"left": [-1] * len(rows), "right": [-1] * len(rows), "lane": None, "offset": None, "heading": None, "curvature": None}
    left, right = ([-1 if row < FIRST_ROW else round(float(x_of(line, row)), 1) for row in rows] for line in lane)
    a, b, c = (lane[0] + lane[1]) / 2
    return {
        "left": left, "right": right,
        "lane": [[round(float(v), 4) for v in line] for line in lane],        # a, b, c of both lines
        "offset": round(float(-b * HEIGHT), 3),                               # meters right of the lane center
        "heading": round(float(np.degrees((a - CENTER_X) / FOCAL)), 2),       # degrees, road direction seen from the car, + is right
        "curvature": round(float(2 * c / (FOCAL ** 2 * HEIGHT)), 6),          # 1/meters, + is a right curve
    }


def track(run):
    rows = np.array(run["rows"], float)
    points = [np.where(np.array(run[side], float) < 0, np.nan, np.array(run[side], float)) for side in ("left", "right")]
    out = {key: run[key] for key in ("model", "view", "shift", "rows", "t", "brightness", "left_conf", "right_conf") if key in run}
    out |= {key: [] for key in ("left", "right", "state", "reason", "lane", "offset", "heading", "curvature")}
    tracker = Tracker()
    for i, t in enumerate(run["t"]):
        state, reason = tracker.update(t, rows, points[0][i], points[1][i])
        out["state"].append(state)
        out["reason"].append(reason)
        for key, value in describe(None if state == "off" else tracker.lane, rows).items():
            out[key].append(value)
    return out


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("run", type=Path, help="a json file from lanes.py")
    args = ap.parse_args()
    raw = json.loads(args.run.read_text())
    clean = track(raw)
    clean["run"] = raw["run"] + "-clean"
    path = args.run.with_suffix("").with_suffix(f".{clean['run']}.json")
    path.write_text(json.dumps(clean, separators=(",", ":")))
    print(f"wrote {path}")
