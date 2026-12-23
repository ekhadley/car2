# RAV4 lane keeping

A webcam finds the lane, and a servo turns the steering wheel by a few degrees to stay in it. The car is a 2014 RAV4 and the target is mostly straight roads. The driver keeps their hands on the wheel. The older version, for another car, is `ekhadley/car` on GitHub: yellow color threshold plus PID.

Status on 2026-12-22: everything runs offline on one recorded drive. **Nothing is connected to the car**, and nothing runs live yet.

## Pipeline

| Step | Command | Result |
|---|---|---|
| Record, on Gale | `~/lanecam/record.sh` (`record.sh` here is a copy) | `~/lanecam/drive_DATE.mkv`, 1280x720 MJPEG, 30-40 GB per hour. Copy it to `data/` |
| Browser copy | `ffmpeg -i data/DRIVE.mkv -c:v h264_nvenc -preset p4 -cq 28 -g 15 -pix_fmt yuv420p -movflags +faststart data/DRIVE.mp4` | video for the viewer |
| Detect | `python lanes.py data/DRIVE.mkv` | `DRIVE.res18.json`, raw points of the two lines. About 100 frames/s on Tav |
| Clean | `python track.py data/DRIVE.res18.json` | `DRIVE.res18-clean.json`, a trusted lane or "off" for each frame |
| Steer | `python steer.py data/DRIVE.res18-clean.json` | adds the wheel angle to that file. Rerun it after every `track.py` |
| Watch | `job start servo-viewer -- .venv/bin/python viewer.py` | http://tav:7440, and `/label` for labeling |

Use the python in `.venv`. The docstring at the top of each script describes its method and its output.

- **Detector:** Ultra-Fast-Lane-Detection v2 with TuSimple weights, in `models/`, from [PINTO_model_zoo entry 324](https://github.com/PINTO0309/PINTO_model_zoo/tree/main/324_Ultra-Fast-Lane-Detection-v2) (its `download.sh`). It sees a crop of the frame (`VIEW` in `lanes.py`) that matches its training videos. With the full frame, the left line is badly wrong.
- **Cleanup:** fits a smooth line to each side, then checks lane width, parallel lines and sudden jumps. It can follow one line for up to 2 seconds. It only uses the past, so it can run live.
- **Steering:** pure pursuit, aiming 1.5 seconds ahead, limited to ±6 degrees at the wheel.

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
| Speed | 55 mph all the time | CAN |
| Steering ratio, understeer | 16, 3 degrees per g | CAN, from normal driving |
| Focal length | 907 px | calibrate the camera |

`HORIZON`, `CENTER_X` and `VIEW` depend on where the camera points. Redo them whenever it is mounted again.

## Hardware

- **Camera:** Logitech "1080P Pro Stream", taped behind the mirror. It needs a rigid mount. Current aim: horizon 54% of the way down the picture, far end of the road 55% across.
- **Servo:** Redcat RER11856, listed by one retailer at 25 kg·cm at 6.8 V. Probably marginal at 1:1, so gear it down about 3:1. No mount yet.
- **Microcontroller:** any of the spare Arduinos or ESPs. Not chosen.
- **CAN adapter:** planned, a CANable 2.0 on the OBD port with its termination off, used in listen-only mode. Steering angle should be message `0x025`, 500 kbit/s. That is known for the 2017 RAV4 and unconfirmed for the 2014.

## Next

1. Small simulator with a basic car model and delay, to choose the look-ahead time and check for weaving.
2. Fix the known problems above.
3. Live version on Gale: measure speed and total delay, and catch the stuck exposure.
4. Logging drive on another day with CAN, steering calculated but not connected. Label some of it as a fresh test.
5. Slow trim for wind and road slope. It needs a car that reacts, so it starts in the simulator.

Before it ever moves the wheel: clear of the airbag, a linkage that slips when the driver turns the wheel, physical stops, power cut by the brake and when the laptop stops responding, a check for the power steering recall (NHTSA 15V144), and a first try in an empty lot.
