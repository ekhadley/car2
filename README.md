# RAV4 lane keeping

A webcam finds the lane, and the car's own power steering motor turns the wheel by a few degrees to stay in it. The car is a 2015 RAV4 LE (FWD, built in Japan) and the target is mostly straight roads. The goal is hands-off lane keeping: the driver watches the road, keeps their hands off the wheel, and takes over when needed. The older version, for another car, is `ekhadley/car` on GitHub: yellow color threshold plus PID.

Status on 2026-12-29: **two halves work, and they are not connected.**

- **Seeing the lane** works on recorded video, and calculates a wheel angle for each frame. Nothing runs live.
- **Steering** works in the parked car: software turns the wheel to an angle and holds it, with normal power assist for the driver, and the steering goes back to stock by itself when the electronics fail. See `notes/power_steering_computer.md`. The car has never moved with it connected.

[`notes/steering_system.html`](notes/steering_system.html) shows how the parts of the planned system fit together, how far each one is, and what is still open. It is a living document: update it once something is solid, not during testing.

## Pipeline

| Step | Command | Result |
|---|---|---|
| Record, on Gale | `~/lanecam/record.sh` (`record.sh` here is a copy) | `~/lanecam/drive_DATE.mkv`, 1280x720 MJPEG, 30-40 GB per hour. Copy it to `data/` |
| Browser copy | `ffmpeg -i data/DRIVE.mkv -c:v h264_nvenc -preset p4 -cq 28 -g 15 -pix_fmt yuv420p -movflags +faststart data/DRIVE.mp4` | video for the viewer |
| Detect | `python lanes.py data/DRIVE.mkv` | `DRIVE.res18.json`, raw points of the two lines. About 100 frames/s on Tav |
| Clean | `python track.py data/DRIVE.res18.json` | `DRIVE.res18-clean.json`, a trusted lane or "off" for each frame |
| Steer | `python steer.py data/DRIVE.res18-clean.json` | adds the wheel angle to that file. Rerun it after every `track.py` |
| Watch | `job start car-viewer -- .venv/bin/python viewer.py` | http://tav:7440, and `/label` for labeling |

Use the python in `.venv`. The docstring at the top of each script describes its method and its output.

- **Detector:** Ultra-Fast-Lane-Detection v2 with TuSimple weights, in `models/`, from [PINTO_model_zoo entry 324](https://github.com/PINTO0309/PINTO_model_zoo/tree/main/324_Ultra-Fast-Lane-Detection-v2) (its `download.sh`). It sees a crop of the frame (`VIEW` in `lanes.py`) that matches its training videos. With the full frame, the left line is badly wrong.
- **Cleanup:** fits a smooth line to each side, then checks lane width, parallel lines and sudden jumps. It can follow one line for up to 2 seconds. It only uses the past, so it can run live.
- **Steering:** pure pursuit, aiming 1.5 seconds ahead, limited to ±6 degrees at the wheel and 20 degrees per second. All three are Claude's guesses, not tuned on a car.

Git holds the code, the labels with their pictures, and the viewer's marks. Drive videos, detections, models and figures are not in it: the first drive's video exists only on Tav (`data/`) and Gale (`~/lanecam/`).

## Evaluation

- `data/labels/labels.jsonl` holds hand labels for 150 of the 215 pictures in `frames.json`. **They can't be regenerated.** If a picture appears twice, the last line counts.
- `python evals.py RUN.json ...` scores runs. "WRONG" means a trusted lane whose center is over 30 cm off, or a lane where there is none.
- `python stress.py` repeats this with damaged video. `python gallery.py data/DRIVE.res18.json` makes `figures/raw_vs_clean.html`.
- **Choose settings on the tune split only.** The test split has not been scored. The limits in `track.py` were chosen after looking at the whole drive, so only a new drive is a fully fair test.
- Don't rerun `pick_frames.py`: it picks the pictures that the labels belong to.

Tune split, frames right / WRONG / off:

| | Raw `res18` | Cleaned |
|---|---|---|
| Random highway (35) | 35 / 0 / 0 | 33 / 0 / 2 |
| Hard frames (34) | 8 / 20 / 6 | 18 / 0 / 16 |

With 0 wrong in 69, the true rate could still be about 4%. Two labels of the same line are typically 1 cm apart. The larger `res34` model is not clearly better.

## Known problems

- **Auto exposure gets stuck at its darkest value.** The first drive is dark and purple from 11 to 29 minutes. Resetting it by hand works: `v4l2-ctl -c auto_exposure=1`, set `exposure_time_absolute`, then `auto_exposure=3`. The cause is unknown and nothing watches for it.
- **Slow to switch on:** one bad frame restarts the half-second wait.
- **One-line mode is the riskiest part.** From a cold start it was once about 40 cm off, at 4:32.
- **A camera turned sideways is not detected.** A 2 degree tilt is.
- **The steering is probably too aggressive.** At 5:45 it asks for the full 6 degrees on a straight road.
- **The model's own confidence is useless:** it barely drops when a line is wrong.
- OpenCV seeking by time in the mkv is off by up to a few tenths of a second. Read frames by packet position, as `pick_frames.py` does.

## Guesses to replace with measurements

| Value | Now | How to get it |
|---|---|---|
| Lens height | 1.52 m, from assuming a 12 ft lane | tape measure |
| Lens distance from the car's centerline | unknown; it aims for the usual 30 cm right of the lane center | tape measure |
| Speed | 55 mph all the time | CAN message `0x0B4`, already logged while driving on 2026-12-25 |
| Steering ratio, understeer | 16, 3 degrees per g | CAN, from normal driving |
| Focal length | 907 px | calibrate the camera |

`HORIZON`, `CENTER_X` and `VIEW` depend on where the camera points. Redo them whenever it is mounted again.

## Hardware

- **Camera:** Logitech "1080P Pro Stream", taped behind the mirror. It needs a rigid mount. Current aim: horizon 54% of the way down the picture, far end of the road 55% across.
- **Steering:** an ESP32 between the torque sensor and the power steering computer. Wiring and use are in `notes/power_steering_computer.md`.
- **CAN adapter:** an MKS CANable V2.0 Pro, with patched firmware because the seller's ignores listen-only mode. It goes on the OBD port with its termination off, in listen-only mode while driving. Wiring and firmware are in `notes/power_steering_computer.md`. On Gale, `python canlog.py` in `~/lanecam` records, and `python probe_lka.py` is the parked test of the power steering computer, which sends to the car. Both need `can_adapter.py` next to them. Steering angle, driver torque, pedals, gear and blinkers were read from the parked car on 2026-12-24.

## Next

The steering hardware has its own list, in `notes/power_steering_computer.md`. On the software side:

1. **A live version on Gale:** camera to wheel angle, without a video file in between. Measure frames per second and the total delay, and catch the stuck exposure.
2. **Connect it to the steering.** `steer.py` counts right as positive, while `push.py`, `hold_angle.py` and the car count left as positive. The car's angle also reads a few degrees off when the wheel is straight. `hold_angle.py` has to follow a moving target, and it only runs in Park, a check that was added for the parked tests.
3. **Switching on and off, and handing over to the driver:** open. The options and what they cost are under "Open design questions" in `notes/power_steering_computer.md`.
4. **Tune it in the car:** look-ahead time, limits, and whether it weaves.
5. **Fix the known problems above**, and the guesses that need measuring.
6. **A logging drive on another day** with CAN and calculated steering, not connected. Label some of it as a fresh test.
7. Slow trim for wind and road slope. It needs a car that reacts, so it can only be tuned while driving.

What can go wrong, and what hasn't been tested, is under "Risks" in `notes/power_steering_computer.md`.
