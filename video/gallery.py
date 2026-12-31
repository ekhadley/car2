"""Every labeled frame with the raw detections next to the cleaned ones: python video/gallery.py data/DRIVE.res18.json

Writes figures/raw_vs_clean.html. Shows the tune split only, so that the test split stays unseen.
"""
import argparse
import base64
import json
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).parent.parent / "live"))
from evals import judge

COLOR = {"left": (26, 194, 255), "right": (255, 196, 53)}
TOP = 340  # the picture above this row is sky
SECTIONS = [
    ("Raw was wrong, cleanup switched off", lambda raw, clean: raw == "WRONG" and clean == "off"),
    ("Raw was wrong, cleanup fixed it", lambda raw, clean: raw == "WRONG" and clean == "right"),
    ("Cleanup is wrong", lambda raw, clean: clean == "WRONG"),
    ("Raw was right, cleanup switched off anyway", lambda raw, clean: raw == "right" and clean == "off"),
    ("Both off", lambda raw, clean: raw == "off" and clean == "off"),
    ("Raw was off, cleanup right", lambda raw, clean: raw == "off" and clean == "right"),
    ("Both right", lambda raw, clean: raw == "right" and clean == "right"),
]
STYLE = """
body { margin: 0; background: #0f1115; color: #d8dce4; font: 15px/1.5 system-ui, sans-serif; }
main { max-width: 1500px; margin: 0 auto; padding: 16px; }
h1 { font-size: 22px; } h2 { font-size: 17px; margin: 30px 0 8px; } h2 span, p { color: #8a92a3; }
.grid { display: grid; grid-template-columns: repeat(auto-fill, minmax(min(100%, 700px), 1fr)); gap: 14px; }
.card { background: #171a21; border-radius: 8px; padding: 8px; }
.pair { display: grid; grid-template-columns: 1fr 1fr; gap: 6px; } img { width: 100%; display: block; border-radius: 4px; }
.card div { font-size: 13px; } .right { color: #59d18c; } .WRONG { color: #ff5c5c; } .off { color: #8a92a3; }
"""


def picture(image, run, i, label, dots):
    image = np.clip(image * max(1, 110 / image.mean()), 0, 255).astype(np.uint8)
    for side in ("left", "right"):
        if label[side]["points"]:
            cv2.polylines(image, [np.array(label[side]["points"]).round().astype(int)], False, (255, 255, 255), 3, cv2.LINE_AA)
        points = [(round(x), y) for x, y in zip(run[side][i], run["rows"]) if x >= 0]
        if dots:
            for p in points:
                cv2.circle(image, p, 7, COLOR[side], -1, cv2.LINE_AA)
        elif points:
            cv2.polylines(image, [np.array(points)], False, COLOR[side], 7, cv2.LINE_AA)
            cv2.polylines(image, [np.array(label[side]["points"]).round().astype(int).reshape(-1, 2)], False, (255, 255, 255), 2, cv2.LINE_AA)
    small = cv2.resize(image[TOP:], (640, 190), interpolation=cv2.INTER_AREA)
    return base64.b64encode(cv2.imencode(".jpg", small, [cv2.IMWRITE_JPEG_QUALITY, 80])[1]).decode()


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("run", type=Path, help="the raw run; its -clean run must exist")
    args = ap.parse_args()
    raw = json.loads(args.run.read_text())
    clean = json.loads(args.run.with_suffix("").with_suffix(f".{raw['run']}-clean.json").read_text())
    t = np.array(raw["t"])
    labels = {label["id"]: label for label in map(json.loads, Path("data/labels/labels.jsonl").read_text().splitlines())}
    cards = {title: [] for title, _ in SECTIONS}
    for f in sorted(json.loads(Path("data/labels/frames.json").read_text()), key=lambda f: f["t"]):
        if f["id"] not in labels or f["split"] != "tune" or f["group"] == "repeat":
            continue
        i, label = int(np.abs(t - f["t"]).argmin()), labels[f["id"]]
        image = cv2.imread(f"data/labels/{f['image']}")
        verdicts = judge(raw, i, label)[0], judge(clean, i, label)[0]
        title = next(title for title, test in SECTIONS if test(*verdicts))
        note = {"both": "both lines", "left": "following the left line", "right": "following the right line", "hold": "keeping the last lane", "off": "off"}[clean["state"][i]] + (f": {clean['reason'][i]}" if clean["reason"][i] else "")
        lane = "" if label["left"]["points"] or label["right"]["points"] else " · you marked no lane here"
        cards[title].append(f'<div class="card"><div>{int(f["t"] // 60)}:{f["t"] % 60:04.1f} · {f["group"]}{lane}</div><div class="pair"><div><img src="data:image/jpeg;base64,{picture(image, raw, i, label, True)}">raw: <b class="{verdicts[0]}">{verdicts[0]}</b></div><div><img src="data:image/jpeg;base64,{picture(image, clean, i, label, False)}">cleaned: <b class="{verdicts[1]}">{verdicts[1]}</b> <span class="off">({note})</span></div></div></div>')
    body = "".join(f'<h2>{title} <span>({len(c)})</span></h2><div class="grid">{"".join(c)}</div>' for title, c in cards.items() if c)
    Path("figures/raw_vs_clean.html").write_text(f'<!doctype html><html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width"><title>Raw vs cleaned lanes</title><style>{STYLE}</style><main><h1>Raw model output vs cleaned lane</h1><p>White is your label. Yellow is the left line, blue is the right line: dots are the raw model output, solid lines are the cleaned lane. No colored lines on the cleaned side means it switched off. "Wrong" means the lane center is more than 30 cm from your label, or that there is no lane there. Dark pictures are brightened.</p>{body}</main></html>')
    print({title: len(c) for title, c in cards.items()})
