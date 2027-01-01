# Repository Guidelines

## Project structure

`live/` holds what runs in the car, `tools/` what is used on Tav around a drive, `video/` the tools for recorded drives, and `scratch/` tests and one-off scripts. New experiments go in `scratch/`, and nothing in `live/` may depend on it. `lanes.py` detects lane boundaries, `track.py` filters unreliable detections, and `steer.py` computes wheel angles. `viewer.py` serves `viewer.html` and `label.html`. `drive.py` runs the same steps live on Gale and steers. `plug.py` always runs there: it serves the dashboard and starts `drive.py` when the car's cable is plugged in. The README lists the files that belong to it. `firmware/esp/` holds the ESP32's program: `core.c` decides, and `main.c` connects it to the hardware.

Git tracks the labeled frames in `data/labels/` and viewer marks in `data/*.marks.json`. Keep drive videos and generated runs in `data/`, ONNX weights in `models/`, and plots in `figures/`. These local assets are ignored.

**Do not rerun `pick_frames.py`.** The hand annotations in `labels.jsonl` depend on the frame IDs in `frames.json`. When correcting a label, append a record through `/label`. The last record for each ID wins.

`notes/steering_system.html` is a living diagram of the whole planned system: what works, what is planned and what is unknown. Keep it in line with the system and the plan, but only once something is solid: a result that has held up, a finished part, or a decided plan. Don't update it in the middle of testing. The comment at the top of the file says what to edit. Measurements and test results go in `notes/power_steering_computer.md`.

In the notes, say where a value or a rule comes from: a measurement, a calculation, a manual, Ethan's choice, or an agent's guess. For a safety measure, say what it protects against and what it costs. Describe risks and open questions without turning them into required steps or bans.

## Setup and local development

From the repository root, run `uv sync --locked` and `source .venv/bin/activate` with Python 3.13 or newer. There is no separate build. See `README.md` for model weights and video preparation.

Replace `DRIVE` with the recording’s filename stem. Run these commands in order.

```sh
python live/lanes.py data/DRIVE.mkv
python live/track.py data/DRIVE.res18.json
python live/steer.py data/DRIVE.res18-clean.json
```

Tracking rewrites the cleaned file. Rerun steering afterward to restore wheel angles. With Tailscale running and a matching MP4 in `data/`, start `python video/viewer.py` and open `http://localhost:7440`.

## Coding style

Use four spaces, `snake_case` for modules and functions, and uppercase constants such as `ROW_ANCHORS`. Group imports at the top. Start scripts with a docstring describing usage and outputs. No formatter or linter is configured.

## Numbers that need tuning

Before tuning a number, ask in this order: Can it be removed? Can it be measured directly while driving? Can a short calibration find it? Keep it fixed if it is a safety limit, a preference of Ethan's, or if halving and doubling it hardly matters. Anything learned needs limits, a warning when it sits at one, and a test that it gets to the right value from a wrong start.

## Testing and evaluation

Use the offline scripts for validation. Nothing real is connected or moved by these:

- After changes to the live program, run `python live/test_drive.py`, after changes to `core.c`, `python firmware/esp/test_core.py`, and after changes to `tools/`, `start.py` or `recorder.py`, `python tools/test_tools.py`, and after changes to `plug.py`, that and `python scratch/test_plug.py`.

- To look into a drive, start with `python tools/report.py DRIVE`. For anything else, `tools/logs.py` reads the recordings and decodes the car's messages, so new scripts don't have to.
- Try changes of `wheel.py` with `python tools/bench.py score` first. It ranks settings, but overshoot in the car is larger than it says.
- Code reaches Gale with `python tools/gale.py start`, which needs it committed.

- Compare matching raw and cleaned runs with `python video/evals.py data/DRIVE.res18.json data/DRIVE.res18-clean.json --list` to locate `WRONG` frames.
- Tune only on the default `tune` split. Reserve `--split test` for held-out evaluation.
- Run `python video/stress.py` to check glare, blur, and camera shifts on labeled clips.

Keep `drive.py` with real devices, `drive_test.py`, `push.py`, `hold_angle.py`, `fail_*.py`, `probe_*.py` and `tools/gale.py` with `start` or `flash` out of routine checks. They can transmit commands to the vehicle, and `drive.py`, `push.py`, `hold_angle.py` and `fail_midpush.py` can move the steering wheel.

## Commits and pull requests

Commits use a descriptive, sentence-case subject. In PRs, explain the change, link relevant issues, and list commands run. For detection changes, compare `right`, `WRONG`, and `off` rates. Include screenshots for viewer changes.
